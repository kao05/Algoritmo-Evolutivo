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

Aqui lo que buscamos predecir el rendimiento que tendrá un movimiento aún con una pieza "rota" su objetivo es que la distancia sea 0. <br>

*Prior:* Si elige la celda $\mathbf{x}$ del JSON, cree que llegará exactamente a $\mathbf{x}$

**Fórmula:** 
$$\mu_0(\mathbf{x}) = - ||\mathbf{x} - \mathbf{x}_{meta}||$$

*Realidad:* El rendimiento real que el robot anota
**Fórmula:** 
$$y = - ||\mathbf{x}_{real} - \mathbf{x}_{meta}||$$


**Fórmula completa de este proceso:**
$$\mu_t(\mathbf{x}) = \mu_0(\mathbf{x}) + \mathbf{k}_*^T (\mathbf{K} + \sigma_{ruido}^2 I)^{-1} (\mathbf{y} - \boldsymbol{\mu}_0)$$

<details>

  <summary>Explicación de la función</summary>
Buscamos el valor más alto.

- $\mu_t(\mathbf{x})$ (El nuevo mapa): Es la nueva predicción de rendimiento para una celda $\mathbf{x}$ que el robot todavía no ha probado.
- $\mu_0(\mathbf{x})$ (La ilusión inicial): Lo que el robot creía antes de moverse. Según tu JSON, esto suele ser un error de $0$ (creía que llegaría perfecto).
- $(\mathbf{y} - \boldsymbol{\mu}_0)$ (El Error o "El Golpe de Realidad"): Es la diferencia entre lo que pasó y lo que esperaba. Si esperaba $0$ cm y quedó a $-15$ cm, el error es $-15$.
- $\mathbf{k}_*^T$ (El Adhesivo del Kernel Matérn): Aquí entra el Matérn 5/2 del que hablamos antes. Este valor mide qué tan "parecida" es la celda $\mathbf{x}$ a la celda que falló $\mathbf{x}_{obs}$. Devuelve un porcentaje (de $0$ a $1$).
- $(\mathbf{K} + \sigma_{ruido}^2 I)^{-1}$ (El factor de corrección): Es una matriz que agrupa todas las pruebas pasadas y asume un pequeño margen de "ruido" físico para no ser demasiado drástico.
</details>

### Kernel Matérn
Es el "motor" interno del Proceso Gaussiano. Su función es propagar la información del daño. Si el robot falla al intentar una postura, el Kernel decide qué tan "parecidas" son las otras posturas del mapa y las marca como probables fracasos también, evitando que el robot pierda el tiempo probando movimientos casi idénticos.Fórmula (Matérn 5/2): $$k(d) = \sigma_v^2 \left( 1 + \frac{\sqrt{5}d}{\rho} + \frac{5d^2}{3\rho^2} \right) \exp\left(-\frac{\sqrt{5}d}{\rho}\right)$$
<details>
<summary>Explicación de la función</summary>
Mide la similitud entre dos comportamientos para saber qué tanto "manchar" el mapa con un error.

- $d$ (Distancia Euclidiana): Es la distancia física entre dos celdas diferentes en tu JSON (la diferencia entre lo que se esperaba que hicieran).
  
- $\sigma_v^2$ (Varianza de la señal): Es un límite que representa qué tan drástico puede llegar a ser el error causado por el motor roto.
  
- $\rho$ (Rho / Escala de longitud):Define el "radio de influencia" del daño. Si es muy bajo, el robot pensará que el daño solo afecta a esa celda exacta. Si es alto, asumiría que si falló ahí, todas las celdas en 20 cm a la redonda también fallarán, acelerando la adaptación.
  
</details>

### UCB (Upper Confidence Bound)

Es el "Tomador de Decisiones". Una vez que el Proceso Gaussiano y el Kernel han ajustado y "manchado" el mapa con las predicciones de fracaso, el robot necesita decidir qué celda de las 50,000 va a probar en su siguiente intento. 
Esta fórmula equilibra ir a lo seguro (explotación) o intentar algo totalmente nuevo (exploración).

**Fórmula:** 

$$\mathbf{x}_{siguiente} = \arg\max_{\mathbf{x} \in Mapa} \left[\mu_t(\mathbf{x}) + \kappa \sigma_t(\mathbf{x}) \right] $$

<details>
<summary>Explicación de la función</summary>
Busca la celda del JSON que obtenga el puntaje total más alto en esta suma.

- $\arg\max$: Representa la búsqueda completa en todo el mapa JSON para quedarse solo con el valor ganador.
- $\mu_t(\mathbf{x})$ **(Explotación):** Es la predicción actual que hace el modelo Gaussiano. El robot dice: "¿Qué tan cerca me dejará esta celda del cubo según lo que he aprendido de mi motor roto?".
- $\sigma_t(\mathbf{x})$ **(Exploración / Incertidumbre):** Representa qué tan inseguro está el robot sobre esa celda. Si es una zona de movimientos que no ha intentado usar desde que se dañó, este valor será alto.
- $\kappa$ **(Kappa):** Es el factor de "personalidad" o curiosidad. Si es $0$, el robot es miedoso y solo usará lo que sabe que medio funciona. Si es un número alto, el robot será curioso e intentará posturas raras que podrían ser la solución perfecta para compensar su daño.

</details>

### Resultados

**Franka Emika Panda**<br>
![Brazo Robótico Franka Emika Panda](Recursos/grafica_mboa_rendimiento.png)