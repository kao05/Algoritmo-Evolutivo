# Proyecto Robótica Cognitiva - Robots que se adaptan como animales

# Descripción
Este proyecto esta diseñado para replicar el concepto de *Trial and Error Intelligence* el cual propone una metologia de adaptacion tras un daño a un modelo robotico similar a la que realizan los animales cuando sufren algun percance en alguna de sus articulaciones, basada en **no** analizar especificamente cual de sus DOF fue dañado, si no cuales de sus comportamientos le permitirian seguir realizando la tarea que estaba desarrollando adaptandose a las circunstancias en las que se encuentra para cumplir su objetivo.

# Brazo robótico (Proyecto)

## Contexto

Para replicar el concepto que se ha desarrollado en el paper *"Cully, A., Clune, J., Tarapore, D., & Mouret, J.-B. (2015). Robots that can adapt like animals. Nature, 521(7553), 503–507."* lo que he planteado a realizar es un brazo robótico el cual se desenvuelva dentro de un ambiente en el software WeBots, con la **meta:** poder sujetar un cubo y colocarlo en una base que se ha determinado como una caja. Implementando el algoritmo planteado en el paper, "dañando" uno de sus DOF impidiendo que este se mueva con naturalidad, recurriendo a utilizar movimientos similares que le permitan continuar y cumplir con su meta.

### Problematica que se resuelve 

Dado que el espacio del problema radicaria en una dimensionalidad de grado 7 por los DOF que tiene el brazo robótico,cuando simulemos el daño y limitemos sus articulaciones caeriamos en la *maldición de la dimencionalidad* al querer probar con tantas diferentes combinaciones posibles de los grados de las articulaciones que este tiene para poder alcanzar el cubo y colocarlo en el espacio determinado como objetivo podria tardar mucho tiempo aparte del poder computacional que este utilizaria para intentar cumplir con la tarea de hacer todas las permutaciones posibles, es por ello que al tener el algoritmo de *Trial and Error Intelligence* no es necesario de un reentrenamiento ni de buscar soluciones, ya que tendriamos mapeadas las acciones posibles que podria ejecutar nuestro robot y de esta manera seguir en marcha con el proceso de cumplir nuestra meta.

### Materiales

- **Franka Emika Panda**![Brazo Robótico Franka Emika Panda](Recursos/Franka-Emika-Panda-robot.png)
- Controladores de Python 
    - `pick_and_place`
    - `GPS_PANDA`
    - `MAP_Elites`
    - `M-BOA`
- Desk
- Cubo
- Caja

# Desarrollo

Para simular todo este proceso ya que se ha planteado el objetivo de nuestro brazo robótico.

## 1. Generación del entorno de trabajo y obtención de coordenadas

1. Se colocaron mesas como espacio de trabajo sobre la plataforma que te brinda WeBots por defecto y se ha colocado el ***robot:*** *Franka Emika Panda*, frente de este se coloco una figura con cuerpo solido en forma de cubo y con fisica para que se pudiera tomar y colocar en la meta, como meta se coloco igualmente un cubo aplanado que sirviera como espacio objetivo.  

2. Gracias a la funcion que esta implementada en WeBots `Supervisor()` se nos fue posible mapear en que coordenadas se encontraba la *"HAND_PANDA"* como los grados de libertad que estaba situado a la hora de estar posicionado justo sobre el cubo antes de sujetarlo. Todo esto con un controlador hecho en python generado llamado `GPS_Panda.py`

## 2. Generación del MAP-Elites
En esta parte del proyecto podemos denominarla como *la manera en la que el robot puede conocerse* mapeando todos los puntos que es posible de alcanzar con un Mapa (tabla asociativa), que registrando un Key-Valor.  

### Conceptos

**Espacio de comportamiento:** Para esto se considero el espacio en el que se desarrolla el robot, es decir $(X,Y,Z)$.

**Genoma:** Para el genoma se considero tomar un array de los *7 grados de libertad* que tiene nuestro brazo robótico, para poder hacer las mutaciones de este entre los grados de libertad que lo permite la documentación del brazo robótico.

**Mapeo (Key-valor)**

- *Key (Clave):* Es la ubicación en el espacio de comportamiento (el índice de la celda $(X, Y, Z)$)
    
- *Valor:* Es una estructura que contiene dos cosas: el **Genoma** (los 7 ángulos) y el **Rendimiento** (el valor de suavidad).

**Función Fitness:** Se considero la formula dada en el mismo paper para medir la "suavidad"(naturalidad) de los movimiento.

$$Performance = -\frac{1}{7} \sum_{i=1}^{7} (p_i - m)^2$$

<details>

  <summary>Explicación de la función</summary>
Buscamos el valor más alto.

- al ponerle un signo menos, el valor más alto posible se convierte en 0 (cuando no hay varianza)

- $p_i:$ Es la posición angular de cada uno de tus 7 motores.

- $m$ Es el promedio de los ángulos de todos los motores en esa pose específica

- $(p_i - m)^2$ Mide qué tan lejos está cada motor del promedio. Se eleva al cuadrado para que las distancias negativas no se cancelen con las positivas y para penalizar mucho más los ángulos que se desvían demasiado

- $1/7$: Divide el total entre el número de motores para obtener el promedio de la desviación (la varianza pura)

</details>

### Mutación 
Mediante *variación Gaussiana* la idea es que si un genoma ya llegó a una región interesante del espacio, sus hijos deberían explorar los alrededores de esa región.

`hijo = padre + ruido_gaussiano(media=0, desviación=σ)`

- Donde σ controla qué tan grande es la mutación

Adaptación para nuestro caso:
`σ_ji = fracción × (límite_max_i - límite_min_i)` 

- Con una fracción de entre 0.05 y 0.10, lo que significa que cada mutación cambia cada joint entre un 5% y 10% de su rango total (8%). Eso garantiza cambios pequeños y proporcionales en todos los joints.

***Mutaciones utilizadas***

1. **Pura** se aplica al inicio cuando el mapa está vacío. Se generan controladores completamente aleatorios dentro de los límites de cada joint, sin partir de ningún padre. Esto garantiza que el mapa tenga cobertura inicial amplia antes de empezar a refinar.
2. **Gaussiana simple** es la operación principal. Se toma un controlador existente del mapa, se le suma ruido gaussiano pequeño a cada joint, y se evalúa el hijo. Si el hijo es mejor en su celda o llena una celda vacía, reemplaza al padre.
3. **Cruzada** ocurre cuando tomas dos controladores del mapa y mezclas sus genes. El hijo toma algunos joints del padre A y otros del padre B. Esto permite combinar características de posturas distintas. 

### Resultados 
Para los resultados de haber mapeado todos los posibles espacios del mapa elite de nuestro brazo robotico hemos obtenido aproximadamente con una simulacion de 108 horas con 35 minutos, un total de ~50,000 coordenadas, con 100,000 iteraciones.

![Grafica del desarrollo de coordenadas](Recursos/grafica_convergencia.png)
![Grafica del desarrollo de soluciones](Recursos/grafica_heatmap_3d.png)


## 3. M-BOA 

Aquí lo que desarrollaremos será en el "mundo real", simularemos el daño en el robot desactivando un motor, y aplicando todos los algoritmos que conlleva este proceso.<br> 
Todo esto será posible gracias a la "memoria muscular" que hemos hecho en el paso anterior.<br>
Esta vez el modelo de la función fitness esta vez estará enfocado a minimizar la distacia que exista entre la pinza de brazo robotico y el centro del cubo.

### Proceso

1. Cargamos la "Memoria muscular" que habiamos creado antes
2. El Daño: Romperemos un motor por código.
3. Intento 1: El robot intenta agarrar el cubo usando el mejor genoma del JSON.
4. GP + Kernel: El script nota el error. El Kernel Matérn actualiza el modelo Gaussiano, "tachando" todas las poses que dependían de utilizar esta articulación
5. Intento 2 (UCB): La fórmula UCB elige la siguiente mejor opción: una pose que llega al cubo compensando con otras articulaciones no dalladas. 
6. Éxito: Tras unos 3 a 5 intentos de prueba y error, el robot encuentra una postura que toma el cubo.

### Modelo Gaussiano (Intuición)

### UCB 
