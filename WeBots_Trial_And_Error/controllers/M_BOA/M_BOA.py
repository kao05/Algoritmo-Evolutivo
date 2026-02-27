import json
import math
import numpy as np
from controller import Supervisor
from sklearn.gaussian_process import GaussianProcessRegressor
from sklearn.gaussian_process.kernels import Matern
import matplotlib.pyplot as plt  # Importamos la librería de gráficas

# ═══════════════════════════════════════════════════════════════
# 1. INICIALIZACIÓN DE WEBOTS Y ROBOT
# ═══════════════════════════════════════════════════════════════
robot = Supervisor()
TIMESTEP = int(robot.getBasicTimeStep())
robot_node = robot.getSelf()
hand_node = robot.getFromDef("PANDA_HAND")

JOINT_NAMES = ["panda_joint1", "panda_joint2", "panda_joint3",
               "panda_joint4", "panda_joint5", "panda_joint6", "panda_joint7"]
joints = []
for name in JOINT_NAMES:
    motor = robot.getDevice(name)
    motor.setVelocity(2.5) # Velocidad segura y realista
    joints.append(motor)

finger_r = robot.getDevice("panda_finger::right")
finger_l = robot.getDevice("panda_finger::left")
finger_r.setPosition(0.04) # Pinzas abiertas listas para buscar
finger_l.setPosition(0.04)

# ═══════════════════════════════════════════════════════════════
# 2. CARGAR LA "MEMORIA MUSCULAR" (MAPA)
# ═══════════════════════════════════════════════════════════════
print("Cargando Memoria Muscular...")
with open('Memoria_muscular.json', 'r') as f:
    mapa_datos = json.load(f)

map_behaviors = [] 
map_genomes = []   
for cell in mapa_datos.values():
    map_behaviors.append(cell['real_xyz'])
    map_genomes.append(cell['genome'])

map_behaviors = np.array(map_behaviors)
map_genomes = np.array(map_genomes)
print(f"¡Cargadas {len(map_behaviors)} posturas aprendidas!")

# ═══════════════════════════════════════════════════════════════
# 3. CONFIGURACIÓN DEL OBJETIVO Y EL CEREBRO (M-BOA)
# ═══════════════════════════════════════════════════════════════
TARGET_POS = np.array([0.70409, -0.00001, 0.82066])

# PRIOR: Distancia negativa desde cada celda aprendida hasta el objetivo
expected_perf = -np.linalg.norm(map_behaviors - TARGET_POS, axis=1)

# Kernel Matérn 5/2 y Proceso Gaussiano
kernel = 1.0 * Matern(length_scale=0.15, nu=2.5)
gp = GaussianProcessRegressor(kernel=kernel, alpha=0.01)

tested_X = []     
tested_Error = [] 

# Variables para la gráfica
historial_intentos = []
historial_distancias = []

KAPPA = 2.0 # Factor de curiosidad/exploración
SUCCESS_THRESHOLD = -0.025 # Éxito = estar a menos de 2.5 cm del punto ideal

# ═══════════════════════════════════════════════════════════════
# 4. BUCLE DE ADAPTACIÓN (LA MISIÓN)
# ═══════════════════════════════════════════════════════════════
print("\n╔" + "═"*50 + "╗")
print("║  INICIANDO MISIÓN DE ADAPTACIÓN (M-BOA)         ║")
print("╚" + "═"*50 + "╝")

MAX_INTENTOS = 150 # Actualizado a 150 según tus instrucciones

for attempt in range(MAX_INTENTOS):
    # --- A) TOMAR DECISIÓN (UCB) ---
    if len(tested_X) == 0:
        best_idx = np.argmax(expected_perf)
    else:
        gp.fit(tested_X, tested_Error)
        mean_error, std_error = gp.predict(map_behaviors, return_std=True)
        mu_total = expected_perf + mean_error
        ucb = mu_total + KAPPA * std_error
        best_idx = np.argmax(ucb)

    # --- B) SIMULAR EL DAÑO (FÍSICAMENTE CORRECTO) ---
    chosen_genome = map_genomes[best_idx].copy()
    chosen_genome[3] = -1.8 

    # --- C) EJECUCIÓN FÍSICA ---
    for i, angle in enumerate(chosen_genome):
        joints[i].setPosition(angle)
    
    robot_node.resetPhysics()
    for _ in range(120): robot.step(TIMESTEP) 

    # --- D) EVALUACIÓN Y APRENDIZAJE ---
    real_pos = hand_node.getPosition()
    actual_perf = -math.dist(real_pos, TARGET_POS)
    distancia_cm = abs(actual_perf) * 100 # Convertir a centímetros
    error = actual_perf - expected_perf[best_idx]
    
    print(f"Intento {attempt+1}: Distancia al objetivo = {distancia_cm:.2f} cm")
    
    # Guardamos los datos para la gráfica
    historial_intentos.append(attempt + 1)
    historial_distancias.append(distancia_cm)

    # Condición de Victoria
    if actual_perf > SUCCESS_THRESHOLD:
        print("\n¡COMPORTAMIENTO ADAPTATIVO ENCONTRADO!")
        print("Envolviendo el cubo y cerrando pinzas...")
        
        finger_r.setPosition(0.0025)
        finger_l.setPosition(0.0025)
        for _ in range(80): robot.step(TIMESTEP)
        break

    # Aprender del fracaso
    tested_X.append(map_behaviors[best_idx])
    tested_Error.append(error)
    expected_perf[best_idx] = -np.inf 

print("\nFase de Agarre Finalizada.")
print("Generando gráfica de rendimiento...")

# ═══════════════════════════════════════════════════════════════
# 5. GENERACIÓN DE GRÁFICA DE APRENDIZAJE
# ═══════════════════════════════════════════════════════════════
plt.figure(figsize=(10, 6))

# Trazar la curva de aprendizaje
plt.plot(historial_intentos, historial_distancias, color='#1f77b4', marker='o', 
         linestyle='-', linewidth=2, markersize=6, label='Error en cada intento')

# Línea de meta (Umbral de éxito: 2.5 cm)
plt.axhline(y=abs(SUCCESS_THRESHOLD)*100, color='#d62728', linestyle='--', 
            linewidth=2, label='Umbral de Éxito (2.5 cm)')

# Configuración del gráfico
plt.title('Curva de Aprendizaje M-BOA (Adaptación al Daño)', fontsize=14, fontweight='bold')
plt.xlabel('Número de Intentos', fontsize=12)
plt.ylabel('Distancia al Objetivo (cm)', fontsize=12)

# Forzar el eje X para que vaya de 5 en 5
limite_x = max(historial_intentos)
# Agregamos +5 para asegurar que el último número se vea correctamente
plt.xticks(np.arange(0, limite_x + 5, 5))

# Limitar el eje Y para no tener números negativos
plt.ylim(bottom=0)

plt.grid(True, linestyle=':', alpha=0.7)
plt.legend(loc='upper right', fontsize=11)

# Guardar la gráfica en la misma carpeta del proyecto
nombre_archivo = 'grafica_mboa_rendimiento.png'
plt.savefig(nombre_archivo, dpi=300, bbox_inches='tight')
plt.close()

print(f"¡Gráfica guardada exitosamente como '{nombre_archivo}'!")

# --- AQUÍ AÑADIREMOS LA FASE DE LLEVARLO A LA CAJA MÁS ADELANTE ---

while robot.step(TIMESTEP) != -1:
    pass