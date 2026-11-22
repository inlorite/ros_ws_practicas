"""Constantes compartidas por los nodos de la práctica 1: articulaciones, nodos, topics y QoS."""

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

ARTICULACIONES_UR3E = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                       'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

NODO_CALCULADOR = 'calculador_cinematico'
NODO_REGISTRADOR = 'registrador_datos'
NODO_EJECUTOR = 'ejecutor_trayectorias'

TOPICO_ESTADOS_ARTICULACIONES = '/joint_states'
TOPICO_ESTADO_CINEMATICO = '/estado_cinematico'
TOPICO_TRAYECTORIA_ACTIVA = '/trayectoria_activa'

# /joint_states llega a ~500 Hz: una cola amplia evita perder muestras si el
# procesamiento se retrasa puntualmente.
PROFUNDIDAD_COLA_DATOS = 100

# La trayectoria activa es un "estado": con TRANSIENT_LOCAL un nodo que se suscriba
# tarde recibe igualmente el último valor publicado.
QOS_TRAYECTORIA_ACTIVA = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
