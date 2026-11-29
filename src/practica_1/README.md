# Práctica 1: extracción y análisis de datos cinemáticos del UR3e

El UR3e simulado recorre tres trayectorias (articular, lineal y circular). Un nodo suscrito
a `/joint_states` calcula la **posición, velocidad y aceleración** de las seis
articulaciones, y se guardan con su marca de tiempo en un **CSV distinto por trayectoria**.

## Requisitos

| Requisito | Solución |
|---|---|
| Suscriptor del estado de las articulaciones | `calculador_cinematico`, suscrito a `/joint_states` (500 Hz) |
| Trayectorias joint, lineal y circular | `ejecutor_trayectorias` las ejecuta con MoveIt |
| Posición, velocidad y aceleración con marca de tiempo, separadas por trayectoria | `registrador_datos` escribe un CSV por trayectoria |
| *Opcional:* mensaje personalizado | `EstadoCinematico.msg` envía las tres magnitudes en un solo mensaje |
| *Opcional:* ingesta inteligente | Solo se publica y guarda mientras alguna articulación supera 0,01 rad/s |

## Funcionamiento

```mermaid
flowchart LR
    eje["<b>ejecutor_trayectorias</b><br/>mueve el robot"]
    robot["<b>UR3e simulado</b><br/>MoveIt + ros2_control"]
    calc["<b>calculador_cinematico</b><br/>posición, velocidad, aceleración<br/>solo con el robot en movimiento"]
    reg["<b>registrador_datos</b>"]
    csv[("Un CSV por<br/>trayectoria")]

    eje -->|"objetivos de MoveIt"| robot
    robot -->|"/joint_states"| calc
    eje -.->|"/trayectoria_activa<br/>nombre de la trayectoria"| calc
    calc -->|"/estado_cinematico<br/>EstadoCinematico"| reg
    reg --> csv

    classDef nodo fill:#dbeafe,stroke:#2563eb,color:#1e3a8a
    classDef externo fill:#f3f4f6,stroke:#6b7280,color:#111827
    classDef datos fill:#dcfce7,stroke:#16a34a,color:#14532d
    class eje,calc,reg nodo
    class robot externo
    class csv datos
```

En azul, los nodos de la práctica. Antes de cada trayectoria el ejecutor publica su nombre
en `/trayectoria_activa`; el calculador lo copia en cada mensaje y el registrador abre un
CSV nuevo cada vez que cambia.

Las trayectorias, encadenadas sin movimientos intermedios:

1. **`trayectoria_1_articular`**: tres movimientos interpolados en el espacio articular.
2. **`trayectoria_2_lineal`**: el efector recorre en línea recta un cuadrado vertical de 10 cm.
3. **`trayectoria_3_circular`**: el efector recorre una circunferencia horizontal de 5 cm de radio.

## Estructura

| Fichero | Contenido |
|---|---|
| `practica1_interfaces/msg/EstadoCinematico.msg` | Mensaje personalizado: cabecera (marca de tiempo), trayectoria, nombres y posición, velocidad y aceleración de cada articulación |
| `practica1/practica1/calculador_cinematico.py` | Nodo suscriptor a `/joint_states` que publica `EstadoCinematico` |
| `practica1/practica1/cinematica.py` | Cálculo de velocidad y aceleración y detección de movimiento (independiente de ROS) |
| `practica1/practica1/registrador_datos.py` | Nodo que guarda cada trayectoria en su CSV |
| `practica1/practica1/ejecutor_trayectorias.py` | Nodo que ejecuta las tres trayectorias y anuncia cuál está activa |
| `practica1/practica1/trayectorias.py` | Poses del cuadrado y de la circunferencia |
| `practica1/practica1/control_robot.py` | Cliente de MoveIt, adaptado de `ejemplos/control_robot.py` |
| `practica1/practica1/comun.py` | Constantes compartidas: articulaciones, nodos, topics y QoS |
| `practica1/practica1/graficador.py` | Script que genera las gráficas de cada CSV |
| `practica1/config/parametros.yaml` | Parámetros de los nodos (umbral, ventana, tamaño de las trayectorias, velocidad) |
| `practica1/launch/practica1.launch.py` | Lanza los tres nodos y lo cierra todo al terminar las trayectorias |

## Ejecución

```bash
# Terminal 1: simulación del robot
ros2 launch launcher_robots_lab_robotica sim_203.launch.py

# Terminal 2: compilar y lanzar la práctica
cd ~/ros_workspace
colcon build --symlink-install --packages-select practica1_interfaces practica1
source install/setup.bash
ros2 launch practica1 practica1.launch.py

# Gráficas (un PNG junto a cada CSV)
ros2 run practica1 graficar_trayectorias ~/ros_workspace/resultados/practica1/<fecha_hora>
```

Con `ejecutar_trayectorias:=false` solo se lanzan el calculador y el registrador, y cada
movimiento que se haga a mano (p. ej. desde RViz) se guarda en `movimiento_01.csv`,
`movimiento_02.csv`...

## Resultados

Cada ejecución crea `~/ros_workspace/resultados/practica1/<fecha_hora>/` con un CSV por
trayectoria. Columnas: `tiempo_absoluto_s`, `tiempo_relativo_s` y, por cada articulación,
`posicion_*` [rad], `velocidad_*` [rad/s] y `aceleracion_*` [rad/s²].

En [`resultados/practica1/ejemplo`](../../resultados/practica1/ejemplo) hay una ejecución
completa con sus gráficas:

![Gráficas de la trayectoria articular](../../resultados/practica1/ejemplo/trayectoria_1_articular.png)

## Decisiones de diseño

- **Velocidad y aceleración.** `/joint_states` solo aporta posiciones fiables, así que se
  derivan. Derivar muestra a muestra (cada 2 ms) amplifica el ruido hasta ±200 rad/s²; por
  eso se ajusta una parábola por mínimos cuadrados a cada ventana de 51 muestras (~0,1 s)
  usando las marcas de tiempo reales (filtro de Savitzky-Golay). La pendiente es la
  velocidad y la curvatura, la aceleración; el ruido baja a ±0,04 rad/s².
- **Sin pérdida de datos al arrancar.** El ejecutor no mueve el robot hasta que el
  calculador y el registrador están suscritos, y `/trayectoria_activa` usa QoS
  *transient local* para que el nombre llegue aunque un nodo se conecte tarde.
- **Configurable.** Los parámetros principales se ajustan en `parametros.yaml` sin
  recompilar; el resto de valores son constantes con nombre, sin valores mágicos.
