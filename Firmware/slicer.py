import re
import math
import serial
import time
from dataclasses import dataclass
from collections import defaultdict

LDU_TO_MM     = 0.4
STUD_LDU      = 20
PLATE_H_LDU   = 8
BRICK_H_LDU   = 24

PORT          = "/dev/ttyACM0"
BAUD          = 115200
SAFE_Z        = -100.0
PICK_Z        = -185.0
BASE_PLACE_Z  = -180.0
FEED_XY       = (0.0, 80.0)

STUD_PITCH_MM = 8

@dataclass
class LDrawBrick:
    colour: int
    x: float
    y: float
    z: float
    rotation: tuple
    part: str

def parse_ldr(filepath: str, transform=None) -> list[LDrawBrick]:
    if transform is None:
        transform = ((0, 0, 0), (1,0,0, 0,1,0, 0,0,1))

    bricks = []
    t_pos, t_rot = transform

    try:
        with open(filepath, "r", encoding="utf-8", errors="replace") as f:
            lines = f.readlines()
    except FileNotFoundError:
        print(f"  [warn] file not found: {filepath}")
        return bricks

    for raw in lines:
        line = raw.strip()
        if not line or line.startswith("0"):
            continue

        parts = line.split()
        line_type = parts[0]

        if line_type == "1":
            if len(parts) < 15:
                continue

            colour = int(parts[1])
            lx, ly, lz = float(parts[2]), float(parts[3]), float(parts[4])
            rot = tuple(float(p) for p in parts[5:14])
            part_name = " ".join(parts[14:]).lower()

            wx, wy, wz = apply_transform(t_pos, t_rot, lx, ly, lz)
            wrot = compose_rotation(t_rot, rot)

            sub_path = find_file(part_name, filepath)
            if sub_path:
                sub_bricks = parse_ldr(sub_path, ((wx, wy, wz), wrot))
                bricks.extend(sub_bricks)
            else:
                bricks.append(LDrawBrick(
                    colour=colour,
                    x=wx, y=wy, z=wz,
                    rotation=wrot,
                    part=part_name
                ))

    return bricks


def find_file(part_name: str, referencing_file: str) -> str | None:
    import os
    base_dir = os.path.dirname(os.path.abspath(referencing_file))

    candidates = [
        os.path.join(base_dir, part_name),
        os.path.join(base_dir, part_name.replace("\\", "/")),
    ]
    for c in candidates:
        if os.path.isfile(c):
            return c
    return None


def apply_transform(t_pos, t_rot, x, y, z):
    a,b,c,d,e,f,g,h,i = t_rot
    rx = a*x + b*y + c*z
    ry = d*x + e*y + f*z
    rz = g*x + h*y + i*z
    return (t_pos[0]+rx, t_pos[1]+ry, t_pos[2]+rz)


def compose_rotation(parent, child):
    a,b,c,d,e,f,g,h,i = parent
    j,k,l,m,n,o,p,q,r = child
    return (
        a*j+b*m+c*p,  a*k+b*n+c*q,  a*l+b*o+c*r,
        d*j+e*m+f*p,  d*k+e*n+f*q,  d*l+e*o+f*r,
        g*j+h*m+i*p,  g*k+h*n+i*q,  g*l+h*o+i*r,
    )


def ldu_to_robot_xy(lx: float, lz: float) -> tuple[float, float]:
    return (lx * LDU_TO_MM, lz * LDU_TO_MM)


def ldu_y_to_robot_z(ly: float, y_max: float) -> float:
    height_ldu = y_max - ly
    return BASE_PLACE_Z + (height_ldu * LDU_TO_MM)


def group_into_layers(bricks: list[LDrawBrick]) -> dict[float, list[LDrawBrick]]:
    layers = defaultdict(list)
    for b in bricks:
        snapped_y = round(b.y / PLATE_H_LDU) * PLATE_H_LDU
        layers[snapped_y].append(b)
    return layers


def build_order(bricks: list[LDrawBrick]) -> list[LDrawBrick]:
    return sorted(bricks, key=lambda b: (-b.y, b.z, b.x))

def generate_commands(bricks: list[LDrawBrick]) -> list[str]:
    if not bricks:
        return []

    y_max = max(b.y for b in bricks)
    cx = sum(b.x for b in bricks) / len(bricks)
    cz = sum(b.z for b in bricks) / len(bricks)

    ordered = build_order(bricks)
    cmds = []

    def move(x, y, z, pump):
        cmds.append(f"{x:.2f},{y:.2f},{z:.2f},{pump}")

    for brick in ordered:
        place_x = (brick.x - cx) * LDU_TO_MM
        place_y = (brick.z - cz) * LDU_TO_MM
        place_z = ldu_y_to_robot_z(brick.y, y_max)

        fx, fy = FEED_XY

        move(fx, fy,      SAFE_Z,   0)
        move(fx, fy,      PICK_Z,   0)
        move(fx, fy,      PICK_Z,   1)
        move(fx, fy,      SAFE_Z,   1)
        move(place_x, place_y, SAFE_Z,   1)
        move(place_x, place_y, place_z,  1)
        move(place_x, place_y, place_z,  0)
        move(place_x, place_y, SAFE_Z,   0)

    move(0.0, 0.0, SAFE_Z, 0)
    return cmds


def send_build(bricks: list[LDrawBrick], port: str = PORT):
    cmds = generate_commands(bricks)
    total_bricks = len(bricks)
    total_cmds   = len(cmds)
    print(f"Sliced {total_bricks} bricks → {total_cmds} commands")

    with serial.Serial(port, BAUD, timeout=30) as ser:
        time.sleep(2)
        ser.reset_input_buffer()

        for i, cmd in enumerate(cmds):
            print(f"[{i+1}/{total_cmds}] → {cmd}")
            ser.write((cmd + "\n").encode())
            ser.flush()

            while True:
                raw = ser.readline().decode(errors="replace").strip()
                if raw:
                    print(f"         ← {raw}")
                if raw == "Reached Target":
                    break
                if raw.startswith("IK failed"):
                    raise RuntimeError(f"IK failure on cmd {i+1}: {cmd!r}\n  Brick: {bricks[i//8]}")


if __name__ == "__main__":
    import sys

    ldr_file = sys.argv[1] if len(sys.argv) > 1 else "model.ldr"
    print(f"Parsing {ldr_file}...") 

    bricks = parse_ldr(ldr_file)
    print(f"Found {len(bricks)} brick references")

    if not bricks: 
        print("No bricks found — check the file path and format.")
        sys.exit(1)

    if "--dry-run" in sys.argv:
        cmds = generate_commands(bricks)
        for c in cmds[:24]:
            print(c)
        print(f"... ({len(cmds)} total commands)")
    else:    
        print("Sending build commands to robot...")