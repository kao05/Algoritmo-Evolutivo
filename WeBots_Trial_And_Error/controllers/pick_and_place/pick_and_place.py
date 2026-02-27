"""
Coordenadas en las que deberia estar el cubo: X=0.639446 , Y=0.0047406 , Z=0.734961
Pick & Place v4 — Versión acelerada
"""
from controller import Supervisor

robot = Supervisor()
TIMESTEP = int(robot.getBasicTimeStep())

JOINT_NAMES = [
    "panda_joint1", "panda_joint2", "panda_joint3",
    "panda_joint4", "panda_joint5", "panda_joint6", "panda_joint7"
]

joints = []
for name in JOINT_NAMES:
    motor = robot.getDevice(name)
    motor.setVelocity(3.0)      # ← AUMENTADO: era 1.5, ahora 3.0 (máximo seguro)
    joints.append(motor)

sensors = []
for name in JOINT_NAMES:
    sensor = robot.getDevice(name + "_sensor")
    sensor.enable(TIMESTEP)
    sensors.append(sensor)

finger_r = robot.getDevice("panda_finger::right")
finger_l = robot.getDevice("panda_finger::left")
finger_r.setVelocity(0.8)       # ← AUMENTADO: era 0.55, ahora 0.8
finger_l.setVelocity(0.8)

sensor_r = robot.getDevice("panda_finger::right_sensor")
sensor_l = robot.getDevice("panda_finger::left_sensor")
sensor_r.enable(TIMESTEP)
sensor_l.enable(TIMESTEP)

GRIPPER_OPEN   = 0.027
GRIPPER_CLOSED = 0.0025

# ═══════════════════════════════════════════════════════════════
# FUNCIONES BASE
# ═══════════════════════════════════════════════════════════════

def set_arm(angles, steps=100):
    for i, angle in enumerate(angles):
        joints[i].setPosition(angle)
    for _ in range(steps):
        robot.step(TIMESTEP)

def set_gripper(position, steps=60):
    finger_r.setPosition(position)
    finger_l.setPosition(position)
    for _ in range(steps):
        robot.step(TIMESTEP)

def wait(steps):
    for _ in range(steps):
        robot.step(TIMESTEP)

def print_joints(label=""):
    angles = [round(s.getValue(), 4) for s in sensors]
    gr = round(sensor_r.getValue(), 4)
    gl = round(sensor_l.getValue(), 4)
    print(f"  [{label}]")
    for name, val in zip(JOINT_NAMES, angles):
        print(f"    {name}: {val}")
    print(f"    finger R={gr}  L={gl}")

def log(n, total, msg):
    print(f"\n{'─'*50}")
    print(f"  PASO {n}/{total}: {msg}")
    print(f"{'─'*50}")

# ═══════════════════════════════════════════════════════════════
# POSES
# ═══════════════════════════════════════════════════════════════

HOME          = [0.0,    0.0,   0.0,  -1.8,   -1.5,   1.571,  0.785]
APPROACH_CUBE = [-0.000, 0.4,  -0.000, -1.195, -1.600, 1.600,  0.790]
GRASP_CUBE    = [-0.000, 1.136,-0.000, -1.195, -1.600, 1.600,  0.790]
LIFT          = [-0.000, 0.1,  -0.000, -1.195, -1.600, 1.600,  0.790]
GOAL          = [ 2.967, 0.916, 0.178, -1.524, -1.662, 1.633,  0.890]
PRE_GOAL      = [ 2.967, 0.2,   0.178, -1.524, -1.662, 1.633,  0.890]


TOTAL = 8

print("\n╔" + "═"*50 + "╗")
print("║   Pick & Place v4 — Versión acelerada           ║")
print("║   Franka Emika Panda — Webots R2025a            ║")
print("╚" + "═"*50 + "╝")

log(1, TOTAL, "Posición HOME")
set_gripper(GRIPPER_OPEN, steps=20)
set_arm(HOME, steps=60)
print_joints("HOME")

log(2, TOTAL, "Abriendo gripper (0.027m)")
set_gripper(GRIPPER_OPEN, steps=20)

log(3, TOTAL, "Aproximándose al cubo")
set_arm(APPROACH_CUBE, steps=55)
print_joints("APPROACH_CUBE")

log(4, TOTAL, "Bajando al cubo")
set_arm(GRASP_CUBE, steps=55)
print_joints("GRASP_CUBE")
wait(15)

log(5, TOTAL, "Cerrando gripper — agarrando cubo")
set_gripper(GRIPPER_CLOSED, steps=35)
print(f"  Gripper: R={round(sensor_r.getValue(),4)}, L={round(sensor_l.getValue(),4)}")
wait(10)

log(6, TOTAL, "Elevando el brazo")
set_arm(LIFT, steps=50)
print_joints("LIFT")

log(7, TOTAL, "Girando hacia la caja (por encima)")
set_arm(PRE_GOAL, steps=70)
print_joints("PRE_GOAL")

log(7, TOTAL, "Bajando al goal")
set_arm(GOAL, steps=55)
print_joints("GOAL")
wait(10)

log(8, TOTAL, "Soltando cubo")
set_gripper(GRIPPER_OPEN, steps=30)

set_arm(PRE_GOAL, steps=35)

print(f"\n{'─'*50}")
print("  Regresando a HOME...")
print(f"{'─'*50}")
set_arm(HOME, steps=65)

print("\n╔" + "═"*50 + "╗")
print("║   ✓ Pick & Place completado (~18 segundos)      ║")
print("╚" + "═"*50 + "╝\n")

while robot.step(TIMESTEP) != -1:
    pass