import xml.etree.ElementTree as ET
import numpy as np
import re
from slicer import generate_commands, send_build, STUD_PITCH_MM
from dataclasses import dataclass


@dataclass
class Brick:
    col: int
    row: int
    layer: int
    
    @property
    def x(self): return self.col
    
    @property
    def y(self): return self.row
    
    @property
    def z(self): return self.layer


NS = {
    'c': 'http://www.collada.org/2005/11/COLLADASchema'
}

def parse_matrix(text: str) -> np.ndarray:
    vals = [float(v) for v in text.split()]
    return np.array(vals).reshape(4, 4)

def extract_bricks_from_collada(path: str) -> list[tuple[int, int, int]]:
    tree = ET.parse(path)
    root = tree.getroot()

    positions = []
    for node in root.findall('.//c:visual_scene//c:node', NS):
        node_id = node.get('id', '')
        matrix_el = node.find('c:matrix', NS)
        if matrix_el is not None:
            print(f"{node_id}: {matrix_el.text[:60]}")    
            print(node.get('id', ''), node.get('name', ''))    
            matrix_el = node.find('c:matrix', NS)
            if matrix_el is None:
                continue
            mat = parse_matrix(matrix_el.text)

            tx, ty, tz = mat[0, 3], mat[1, 3], mat[2, 3]
            positions.append((tx, ty, tz))

    if not positions:
        raise ValueError("No placed nodes with matrix transforms found in file.")

    return _positions_to_grid(positions)


def _positions_to_grid(
    positions: list[tuple[float, float, float]]
) -> list[tuple[int, int, int]]:
    LDU_PER_STUD  = 20.0
    LDU_PER_LAYER = 8.0

    min_y = min(p[1] for p in positions)

    grid = set()
    for tx, ty, tz in positions:
        col   = round(tx / LDU_PER_STUD)
        row   = round(tz / LDU_PER_STUD)
        layer = round((ty - min_y) / LDU_PER_LAYER)
        print(f"  raw=({tx:.1f},{ty:.1f},{tz:.1f}) -> col={col}, row={row}, layer={layer}")
        grid.add((col, row, layer))

    return sorted(
        [Brick(col, row, layer) for col, row, layer in grid],
        key=lambda b: (b.layer, b.row, b.col)
    )

def print_layer_map(bricks: list):
    if not bricks:
        print("No bricks.")
        return
    max_layer = max(b.layer for b in bricks)
    for layer in range(max_layer + 1):
        layer_bricks = {(b.col, b.row) for b in bricks if b.layer == layer}
        if not layer_bricks:
            continue
        cols = [c for c, r in layer_bricks]
        rows = [r for c, r in layer_bricks]
        print(f"\nLayer {layer}:")
        for r in range(min(rows), max(rows) + 1):
            row_str = ""
            for c in range(min(cols), max(cols) + 1):
                row_str += "█ " if (c, r) in layer_bricks else ". "
            print(f"  {row_str}")

if __name__ == "__main__":
    import sys

    if len(sys.argv) < 2:
        print("Usage: python collada_slicer.py model.dae [--dry-run] [--port /dev/ttyACM0]")
        sys.exit(1)

    dae_path  = sys.argv[1]
    dry_run   = "--dry-run" in sys.argv
    port_arg  = next((sys.argv[i+1] for i, a in enumerate(sys.argv) if a == "--port"), None)

    print(f"Parsing {dae_path}...")

    bricks = extract_bricks_from_collada(dae_path)

    print_layer_map(bricks)
    cmds = generate_commands(bricks)
    print(f"\nGenerated {len(cmds)} commands")

    if dry_run:
        print("\n-- Dry run (first 20 commands) --")
        for c in cmds[:20]:
            print(" ", c)
    else:
        port = port_arg or "/dev/ttyACM0"
        send_build(bricks, port=port)