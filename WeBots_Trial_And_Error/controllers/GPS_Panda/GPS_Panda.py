from controller import Supervisor

# ═══════════════════════════════════════════════════════════════
# INICIALIZACIÓN
# ═══════════════════════════════════════════════════════════════
robot = Supervisor()
TIMESTEP = int(robot.getBasicTimeStep())

# --- RASTREO DE NODOS (Supervisor) ---
hand_node = robot.getFromDef("PANDA_HAND")
cube_node = robot.getFromDef("CUBO")

# ═══════════════════════════════════════════════════════════════
# CONFIGURACIÓN DE DISPOSITIVOS - VELOCIDAD NORMALIZADA
# ═══════════════════════════════════════════════════════════════
JOINT_NAMES = ["panda_joint1", "panda_joint2", "panda_joint3",
               "panda_joint4", "panda_joint5", "panda_joint6", "panda_joint7"]

joints = []
for name in JOINT_NAMES:
    motor = robot.getDevice(name)
    # Bajamos de 2.2 a 1.0 para mayor estabilidad y evitar inercias
    motor.setVelocity(1.0) 
    joints.append(motor)

# Gripper calibrado
finger_r = robot.getDevice("panda_finger::right")
finger_l = robot.getDevice("panda_finger::left")
finger_r.setVelocity(0.2) # Movimiento de dedos suave
finger_l.setVelocity(0.2)

GRIPPER_OPEN = 0.027 

# ═══════════════════════════════════════════════════════════════
# FUNCIONES DE CONTROL ESTABLE
# ═══════════════════════════════════════════════════════════════

def set_arm(angles, steps=120): # Aumentamos pasos para dar tiempo al movimiento
    for i, angle in enumerate(angles): 
        joints[i].setPosition(angle)
    for _ in range(steps): 
        robot.step(TIMESTEP)

def set_gripper(position, steps=50):
    finger_r.setPosition(position)
    finger_l.setPosition(position)
    for _ in range(steps):
        robot.step(TIMESTEP)

def get_coords(node):
    if node:
        pos = node.getPosition()
        return [round(p, 5) for p in pos]
    return [0, 0, 0]

# ═══════════════════════════════════════════════════════════════
# POSES
# ═══════════════════════════════════════════════════════════════
HOME = [0.0, 0.0, 0.0, -1.8, -1.5, 1.571, 0.785]
GRASP_CUBE = [-0.000, 1.136, -0.000, -1.195, -1.600, 1.600, 0.790]
PRE_GOAL      = [ 2.967, 0.2,   0.178, -1.524, -1.662, 1.633,  0.890]
GOAL          = [ 2.967, 0.916, 0.178, -1.524, -1.662, 1.633,  0.890]

# ═══════════════════════════════════════════════════════════════
# EJECUCIÓN DEL MAPEADO
# ═══════════════════════════════════════════════════════════════

print("\n" + "═"*50)
print("  ESTADO: MAPEADO DE PRECISIÓN")
print("═"*50)

# 1. Preparación: Dedos abiertos desde el segundo 0
set_gripper(GRIPPER_OPEN)

# 2. Movimiento a Home
print("[1/2] Moviendo a Home...")
set_arm(GOAL, steps=100)

"""
# 3. Movimiento al Cubo (Suave)
print("[2/2] Descendiendo al cubo con cuidado...")
set_arm(GRASP_CUBE, steps=150) # Más tiempo para estabilizar la física
"""


# 4. Captura de datos
hand_xyz = get_coords(hand_node)
#cube_xyz = get_coords(cube_node)

print(f"\n[DATOS CAPTURADOS]")
print(f"  Hand XYZ: {hand_xyz}")
#print(f"  Cube XYZ: {cube_xyz}")

"""
# Cálculo de Performance (Distancia)
dist = ((hand_xyz[0]-cube_xyz[0])**2 + (hand_xyz[1]-cube_xyz[1])**2 + (hand_xyz[2]-cube_xyz[2])**2)**0.5
print(f"  Precisión del agarre: {round(dist*100, 2)} cm de error")
print("═"*50 + "\n")
"""

while robot.step(TIMESTEP) != -1:
    pass