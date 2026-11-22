# Práctica 1: extracción y análisis de datos cinemáticos del UR3e

El robot UR3e (simulado) recorre tres trayectorias (articular, lineal y circular) y se
registran la **posición, velocidad y aceleración** de sus seis articulaciones frente al
tiempo, en un fichero CSV distinto por trayectoria.

## Paquetes

| Paquete | Tipo | Contenido |
|---|---|---|
| `practica1_interfaces` | ament_cmake | Mensaje personalizado `EstadoCinematico.msg` |
| `practica1` | ament_python | Nodos, launch y configuración |

## Arquitectura

```
/joint_states ──► calculador_cinematico ──► /estado_cinematico ──► registrador_datos ──► CSV
 (500 Hz)          (pos, vel, acc;           (EstadoCinematico)     (un CSV por
                    solo en movimiento)                              trayectoria)
                          ▲
                          │ /trayectoria_activa (nombre de la trayectoria en curso)
                          │
                  ejecutor_trayectorias ──► MoveIt (move_group)
```

| Nodo | Qué hace |
|---|---|
| `calculador_cinematico` | Suscriptor de `/joint_states`. Calcula velocidad y aceleración y publica las tres magnitudes juntas en un `EstadoCinematico`, **solo mientras el robot se mueve**. |
| `registrador_datos` | Guarda cada `EstadoCinematico` en el CSV de su trayectoria. |
| `ejecutor_trayectorias` | Mueve el robot con MoveIt por las tres trayectorias y anuncia cuál está activa. |
| `graficar_trayectorias` | Script (no es un nodo) que dibuja las gráficas de cada CSV. |

### Las tres trayectorias

1. **`trayectoria_1_articular`** (joint): tres movimientos interpolados en el espacio
   articular, terminando en la posición inicial.
2. **`trayectoria_2_lineal`**: el efector final recorre en línea recta un cuadrado
   vertical de 10 cm de lado (cuatro tramos lineales).
3. **`trayectoria_3_circular`**: el efector final da una vuelta a una circunferencia
   horizontal de 5 cm de radio (72 puntos).

Cada trayectoria empieza donde acaba la anterior, así no hay movimientos intermedios
sin etiquetar.

## Ejecución

```bash
# Terminal 1: simulación del robot
ros2 launch launcher_robots_lab_robotica sim_203.launch.py     # o ./lab.sh sim 203

# Terminal 2: compilar y lanzar la práctica
cd ~/ros_workspace
colcon build --symlink-install --packages-select practica1_interfaces practica1
source install/setup.bash
ros2 launch practica1 practica1.launch.py
```

El robot recorre las tres trayectorias y, al terminar, el launch se cierra solo. Los
datos quedan en `~/ros_workspace/resultados/practica1/<fecha_hora>/`:

```
trayectoria_1_articular.csv
trayectoria_2_lineal.csv
trayectoria_3_circular.csv
```

Columnas de cada CSV: `tiempo_absoluto_s`, `tiempo_relativo_s` y, por cada articulación,
`posicion_<articulacion>` [rad], `velocidad_<articulacion>` [rad/s] y
`aceleracion_<articulacion>` [rad/s²].

Para generar las gráficas (un PNG junto a cada CSV):

```bash
ros2 run practica1 graficar_trayectorias ~/ros_workspace/resultados/practica1/<fecha_hora>
```

En `resultados/practica1/` hay una ejecución de ejemplo con sus gráficas.

### Registrar movimientos manuales

Con `ejecutar_trayectorias:=false` solo se lanzan el calculador y el registrador. Cada
movimiento que se haga (por ejemplo desde RViz) se guarda en su propio CSV
(`movimiento_01.csv`, `movimiento_02.csv`...):

```bash
ros2 launch practica1 practica1.launch.py ejecutar_trayectorias:=false
```

### Herramientas útiles

```bash
ros2 topic echo /estado_cinematico     # ver el mensaje personalizado
ros2 run rqt_graph rqt_graph           # ver los nodos y topics conectados
```

## Decisiones de diseño

- **Cálculo de velocidad y aceleración.** `/joint_states` solo da posiciones fiables (en
  simulación la velocidad llega a cero y la aceleración no se publica nunca), así que
  ambas se calculan derivando la posición respecto a la marca de tiempo de cada mensaje.
  Derivar muestra a muestra (cada 2 ms) amplifica muchísimo el ruido: en las pruebas la
  aceleración salía de ±200 rad/s² cuando la real es de ±1 rad/s². Por eso se ajusta una
  parábola por mínimos cuadrados a cada ventana de 51 muestras (~0,1 s), usando las
  marcas de tiempo reales (filtro de Savitzky-Golay): la pendiente es la velocidad y la
  curvatura, la aceleración. El ruido de la aceleración baja a ±0,04 rad/s².
- **Ingesta inteligente.** Una muestra se guarda solo si alguna articulación supera
  0,01 rad/s. Los periodos con el robot parado (antes, entre y después de las
  trayectorias) no se registran.
- **Separación por trayectoria.** El ejecutor publica el nombre de la trayectoria en
  `/trayectoria_activa` (QoS *transient local*, para que lo reciba también quien se
  suscriba tarde) y el calculador lo copia en cada mensaje. El registrador abre un CSV
  nuevo cada vez que cambia el nombre.
- **Arranque sin pérdida de datos.** Los nodos recién lanzados tardan un poco en
  descubrirse y, mientras tanto, los mensajes entre ellos se pierden. El ejecutor espera
  a que el calculador y el registrador estén suscritos antes de mover el robot.
- **Todo configurable.** Los parámetros (umbral, ventana, tamaño de las trayectorias,
  velocidad...) están en `practica1/config/parametros.yaml`.
- **`control_robot.py`** es una adaptación del ejemplo de la asignatura
  (`ejemplos/control_robot.py`) reducida a lo necesario y con docstrings y tipos.
