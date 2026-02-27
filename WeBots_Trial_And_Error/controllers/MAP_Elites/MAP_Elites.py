#Importe de librerias 
import random
import json
import math
from controller import Supervisor
import matplotlib.pyplot as plt

# ═══════════════════════════════════════════════════════════════
# INICIALIZACIÓN DE WEBOTS
# ═══════════════════════════════════════════════════════════════
robot = Supervisor() #Funcion que nos permite mapear las coordenadas y GOF del robot
TIMESTEP = int(robot.getBasicTimeStep()) # Es el "pulso" o reloj de la simulación de Webots. Define cuántos milisegundos de física se calculan en cada paso.
hand_node = robot.getFromDef("PANDA_HAND") # Argumento para tomar como argumento el donde se encuentran las pinzas del "panda"

JOINT_NAMES = ["panda_joint1", "panda_joint2", "panda_joint3",
               "panda_joint4", "panda_joint5", "panda_joint6", "panda_joint7"]
joints = []
for name in JOINT_NAMES:
    motor = robot.getDevice(name)
    # LÍMITE DE VELOCIDAD: Crucial para que no explote en modo Rápido
    motor.setVelocity(2.5) 
    joints.append(motor)

finger_r = robot.getDevice("panda_finger::right")
finger_l = robot.getDevice("panda_finger::left")

finger_r.setPosition(0.04)
finger_l.setPosition(0.04)

# Obtener el nodo raíz del robot para resetear físicas
robot_node = robot.getSelf()
# ═══════════════════════════════════════════════════════════════
# LÍMITES EXPLÍCITOS DE LAS ARTICULACIONES 
# ═══════════════════════════════════════════════════════════════
# Orden:         [  J1,    J2,    J3,    J4,    J5,    J6,    J7 ]
MIN_LIMITS = [-2.965, -1.825, -2.965, -3.135, -2.965, -0.085, -2.965]
MAX_LIMITS = [ 2.965,  1.825,  2.965, -0.400,  2.965,  3.815,  2.965]

def clamp(valor, min_val, max_val):
    """Función candado: Fuerza a que un valor no pase de sus límites."""
    return max(min_val, min(valor, max_val))

# ═══════════════════════════════════════════════════════════════
# RESTRICCIONES DEL ENTORNO
# ═══════════════════════════════════════════════════════════════
RESOLUTION = 0.02 # Celdas de 2 cm (0.02 m)

# "Espacio Útil": Filtra posturas inútiles (techo, suelo, colisiones)
MIN_X, MAX_X = -0.80, 0.80  # Cubre desde la Caja (-0.6) hasta el Cubo (0.65)
MIN_Y, MAX_Y = -1.75, 1.75  # Ancho de la mesa aproximado
MIN_Z, MAX_Z = 0.73, 1.20   

#Funcion para evitar muestraer espacios fuera de lo comun 
def is_within_workspace(x, y, z):
    """Filtro rápido: Descarta posturas que están fuera de la zona segura."""
    return (MIN_X <= x <= MAX_X) and (MIN_Y <= y <= MAX_Y) and (MIN_Z <= z <= MAX_Z)

def get_cell_index(x, y, z):
    """Convierte las coordenadas (X, Y, Z) a un índice de celda (Voxel).
    Convierte coordenadas continuas con muchos decimales"""
    return (int(x / RESOLUTION), int(y / RESOLUTION), int(z / RESOLUTION))

def calculate_fitness(genome):
    """Suavidad del movimiento (Ecuación del paper: Varianza negativa)"""
    m = sum(genome) / 7.0
    variance = sum((p - m)**2 for p in genome) / 7.0 #<- Formula explicada en el paper
    return -variance

# ═══════════════════════════════════════════════════════════════
# OPERADORES DE MUTACIÓN
# ═══════════════════════════════════════════════════════════════
#Primer operador de mutacion 
def random_genome():
    """1. Mutación Pura: Totalmente aleatorio dentro de los límites."""
    return [random.uniform(MIN_LIMITS[i], MAX_LIMITS[i]) for i in range(7)]

#Segundo operador de mutacion 
def mutate_gaussian(parent):
    """2. Gaussiana Simple: Ruido gaussiano (5%) forzado a quedarse en los límites."""
    child = []
    for i in range(7):
        rango = MAX_LIMITS[i] - MIN_LIMITS[i]
        sigma = 0.05 * rango # Mutación del 5% del rango del motor
        
        gen_mutado = parent[i] + random.gauss(0, sigma)
        gen_seguro = clamp(gen_mutado, MIN_LIMITS[i], MAX_LIMITS[i])
        
        child.append(gen_seguro)
    return child

def crossover(parent1, parent2):
    """3. Cruzada: Intercambia genes de dos padres con 50% de probabilidad."""
    return [parent1[i] if random.random() < 0.5 else parent2[i] for i in range(7)]

# ═══════════════════════════════════════════════════════════════
# BUCLE PRINCIPAL (MAP-ELITES)
# ═══════════════════════════════════════════════════════════════
mapa_elites = {} 
TOTAL_ITERATIONS = 100000  
INITIAL_BATCH = 100

# Variables para guardar el historial de la gráfica
historial_iteraciones = []
historial_celdas = []

print("\n╔" + "═"*50 + "╗")
print("║  MAP-ELITES OPTIMIZADO PARA EL ENTORNO (3D)     ║")
print("╚" + "═"*50 + "╝")

for iteration in range(TOTAL_ITERATIONS):
    # --- 1. SELECCIÓN Y MUTACIÓN ---
    if iteration < INITIAL_BATCH or len(mapa_elites) < 2:
        test_genome = random_genome()
    else:
        padre_key = random.choice(list(mapa_elites.keys()))
        padre = mapa_elites[padre_key]['genome']
        
        # 80% Gaussiana, 20% Crossover
        if random.random() < 0.8:
            test_genome = mutate_gaussian(padre)
        else:
            padre2_key = random.choice(list(mapa_elites.keys()))
            padre2 = mapa_elites[padre2_key]['genome']
            test_genome = crossover(padre, padre2)

    # --- 2. SIMULAR FÍSICA ---
    for i, angle in enumerate(test_genome):
        joints[i].setPosition(angle)

    # Matamos cualquier inercia o fuerza acumulada del latigazo inicial
    robot_node.resetPhysics()
    # Dar tiempo para estabilizar la posición

    for _ in range(120): 
        robot.step(TIMESTEP)

    # --- 3. LEER Y VALIDAR COORDENADAS ---
    pos = hand_node.getPosition()
    x, y, z = pos[0], pos[1], pos[2]
    
    # Ignorar automáticamente si colisiona con la mesa o está fuera de zona
    if not is_within_workspace(x, y, z):
        continue 

    # --- 4. CALCULAR FITNESS Y MAPEAR ---
    cell_idx = get_cell_index(x, y, z)
    fitness = calculate_fitness(test_genome)

    # Elitismo: Guardar si la celda está vacía o si la nueva postura es más suave
    if cell_idx not in mapa_elites or fitness > mapa_elites[cell_idx]['fitness']:
        mapa_elites[cell_idx] = {
            'genome': test_genome,
            'fitness': fitness,
            'real_xyz': pos
        }

        # Guardar datos para la gráfica cada 100 iteraciones
    if iteration % 100 == 0:
        historial_iteraciones.append(iteration)
        historial_celdas.append(len(mapa_elites))
        
    if iteration % 1000 == 0:
        print(f"Iteración {iteration}/{TOTAL_ITERATIONS} | Celdas descubiertas: {len(mapa_elites)}")

# --- 5. GUARDAR MAPA EN JSON ---
with open('mapa_elites_entorno.json', 'w') as f:
    json.dump({str(k): v for k, v in mapa_elites.items()}, f, indent=4)

print(f"\n¡Mapeo terminado! {len(mapa_elites)} posturas guardadas.")
print("Generando gráficas... Por favor espera un momento.")

# ═══════════════════════════════════════════════════════════════
# GENERACIÓN DE GRÁFICAS (NUEVO)
# ═══════════════════════════════════════════════════════════════

# 1. Gráfica de Convergencia (Celdas vs Iteraciones)
plt.figure(figsize=(10, 5))
plt.plot(historial_iteraciones, historial_celdas, color='#2ca02c', linewidth=2.5)
plt.title('Curva de Descubrimiento de Soluciones (MAP-Elites)', fontsize=14)
plt.xlabel('Número de Iteraciones', fontsize=12)
plt.ylabel('Celdas Útiles Descubiertas', fontsize=12)
plt.grid(True, linestyle='--', alpha=0.7)
plt.savefig('grafica_convergencia.png', dpi=300, bbox_inches='tight')
plt.close()

# 2. Heatmap 3D del Espacio de Soluciones
fig = plt.figure(figsize=(12, 8))
ax = fig.add_subplot(111, projection='3d')

# Extraer coordenadas y fitness de todas las celdas guardadas
xs = [data['real_xyz'][0] for data in mapa_elites.values()]
ys = [data['real_xyz'][1] for data in mapa_elites.values()]
zs = [data['real_xyz'][2] for data in mapa_elites.values()]
fitness_vals = [data['fitness'] for data in mapa_elites.values()]

# Crear el scatter plot (nube de puntos). 'c' define el color basado en el fitness.
# Usamos el mapa de color 'plasma' (colores brillantes = mejor suavidad)
scatter = ax.scatter(xs, ys, zs, c=fitness_vals, cmap='plasma', marker='o', alpha=0.6, s=15)

# Añadir barra de colores
cbar = fig.colorbar(scatter, ax=ax, shrink=0.7, aspect=20)
cbar.set_label('Suavidad (Fitness: más cerca de 0 es mejor)', rotation=270, labelpad=20)

ax.set_title('Espacio de Soluciones 3D (Heatmap de Suavidad)', fontsize=14)
ax.set_xlabel('Eje X (Mesa)', fontsize=10)
ax.set_ylabel('Eje Y (Mesa)', fontsize=10)
ax.set_zlabel('Eje Z (Altura)', fontsize=10)

# Ajustar los límites de la gráfica visualmente a tu Bounding Box
ax.set_xlim([MIN_X, MAX_X])
ax.set_ylim([MIN_Y, MAX_Y])
ax.set_zlim([MIN_Z, MAX_Z])

plt.savefig('grafica_heatmap_3d.png', dpi=300, bbox_inches='tight')
plt.close()

print("¡Gráficas guardadas con éxito como 'grafica_convergencia.png' y 'grafica_heatmap_3d.png' en la carpeta de tu proyecto!")

while robot.step(TIMESTEP) != -1:
    pass