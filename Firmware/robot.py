import sys
import uselect
import time
from machine import Pin, PWM
from kinematics import ik

class DeltaServo:
    def __init__(self, pin):
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(50)
        
    def set_angle(self, angle):
        duty = int(((angle + 90) / 180) * 6553 + 1638) 
        self.pwm.duty_u16(duty)

servos = [DeltaServo(0), DeltaServo(1), DeltaServo(2)]
pump = Pin(15, Pin.OUT)
state = "IDLE"
commands = []
path_queue = []
current_pump_setting = 0

spoll = uselect.poll()
spoll.register(sys.stdin, uselect.POLLIN)

current_pos = [0, 0, -140]

def get_input():
    if spoll.poll(0):
        return sys.stdin.readline().strip()
    return None

current_angles = ik(current_pos[0], current_pos[1], current_pos[2])
if current_angles is None:
    print("Initial position is unreachable")
    sys.exit(1)
else:
    for i in range(3):
        servos[i].set_angle(current_angles[i])
    time.sleep(1)

while True:
    line = get_input()
    if line:
        commands.append(line)
        if state == "IDLE":
            state = "PLAN"

    if state == "PLAN":
        if commands:
            cmd = commands.pop(0)
            parts = cmd.split(',')
            if len(parts) < 4: continue
            
            target_xyz = [float(p) for p in parts[:3]]
            target_pump = int(parts[3])

            dist = sum((target_xyz[i] - current_pos[i])**2 for i in range(3))**0.5
            steps = max(int(dist / 2), 1)
            
            for step in range(1, steps + 1):
                inter_xyz = [
                    current_pos[i] + (target_xyz[i] - current_pos[i]) * step / steps for i in range(3)
                ]
                
                angles = ik(inter_xyz[0], inter_xyz[1], inter_xyz[2])
                
                if angles:
                    is_last = (step == steps)
                    step_pump = target_pump if is_last else current_pump_setting
                    path_queue.append((angles, step_pump))
                else:
                    print("IK failed for point:", inter_xyz)

            current_pos = target_xyz
            current_pump_setting = target_pump
            state = "MOVE"
    elif state == "MOVE":
        if path_queue:
            target_angles, target_pump = path_queue.pop(0)
            
            for i in range(3):
                servos[i].set_angle(target_angles[i])
            
            if pump.value() != target_pump:
                pump.value(target_pump)
                time.sleep(0.3)
            
            time.sleep(0.02)
                
        else:
            state = "IDLE"
            print("Reached Target")