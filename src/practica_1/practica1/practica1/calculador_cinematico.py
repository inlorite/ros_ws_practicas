"""Nodo suscriptor que calcula la cinemática articular del robot en tiempo real.

Se suscribe a /joint_states, calcula posición, velocidad y aceleración de cada
articulación y, solo mientras el robot se mueve, publica el resultado en un único
mensaje personalizado (practica1_interfaces/EstadoCinematico) etiquetado con el
nombre de la trayectoria en curso.
"""

from typing import List, Optional

from practica1.cinematica import DetectorMovimiento, EstimadorCinematico, MuestraCinematica
from practica1.cinematica import ordenar_por_nombre
from practica1.comun import ARTICULACIONES_UR3E, NODO_CALCULADOR, PROFUNDIDAD_COLA_DATOS
from practica1.comun import QOS_TRAYECTORIA_ACTIVA
from practica1.comun import TOPICO_ESTADO_CINEMATICO, TOPICO_ESTADOS_ARTICULACIONES
from practica1.comun import TOPICO_TRAYECTORIA_ACTIVA
from practica1_interfaces.msg import EstadoCinematico
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String

NANOSEGUNDOS_POR_SEGUNDO = 1e9


class CalculadorCinematico(Node):
    """Calcula y publica el estado cinemático de las articulaciones del robot."""

    def __init__(self) -> None:
        """Declara los parámetros y crea el suscriptor y los publicadores."""
        super().__init__(NODO_CALCULADOR)

        self._articulaciones: List[str] = list(
            self.declare_parameter('articulaciones', ARTICULACIONES_UR3E).value)
        umbral_velocidad: float = self.declare_parameter('umbral_velocidad', 0.01).value
        tiempo_minimo_parado: float = self.declare_parameter('tiempo_minimo_parado', 0.5).value
        tamano_ventana: int = self.declare_parameter('tamano_ventana', 51).value
        self._prefijo_movimiento_libre: str = self.declare_parameter(
            'prefijo_movimiento_libre', 'movimiento').value

        self._estimador = EstimadorCinematico(tamano_ventana)
        self._detector = DetectorMovimiento(umbral_velocidad, tiempo_minimo_parado)

        # Nombre de la trayectoria anunciada por el ejecutor ('' si no hay ninguna)
        self._trayectoria_activa = ''
        # Etiqueta para los movimientos que no pertenecen a una trayectoria anunciada
        # (p. ej. al mover el robot desde RViz): cada uno se numera por separado.
        self._contador_movimientos_libres = 0
        self._etiqueta_movimiento_libre: Optional[str] = None

        self._publicador = self.create_publisher(
            EstadoCinematico, TOPICO_ESTADO_CINEMATICO, PROFUNDIDAD_COLA_DATOS)
        self.create_subscription(
            JointState, TOPICO_ESTADOS_ARTICULACIONES, self._al_recibir_estado,
            PROFUNDIDAD_COLA_DATOS)
        self.create_subscription(
            String, TOPICO_TRAYECTORIA_ACTIVA, self._al_recibir_trayectoria,
            QOS_TRAYECTORIA_ACTIVA)

        self.get_logger().info(
            f'Calculando la cinemática de {len(self._articulaciones)} articulaciones '
            f'(ventana de derivación: {tamano_ventana} muestras, '
            f'umbral de movimiento: {umbral_velocidad} rad/s)')

    def _al_recibir_trayectoria(self, mensaje: String) -> None:
        """Actualiza la trayectoria en curso anunciada por el ejecutor."""
        self._trayectoria_activa = mensaje.data
        if mensaje.data:
            self.get_logger().info(f'Trayectoria activa: {mensaje.data}')

    def _al_recibir_estado(self, mensaje: JointState) -> None:
        """Procesa cada lectura de /joint_states."""
        posicion = ordenar_por_nombre(self._articulaciones, mensaje.name, mensaje.position)
        # Los mensajes que no contienen todas las articulaciones del brazo (p. ej. los
        # de la pinza, que se publican en el mismo topic) no son útiles aquí.
        if posicion is None:
            return

        muestra = self._estimador.actualizar(self._tiempo_del_mensaje(mensaje), posicion)
        if muestra is None:
            return

        en_movimiento, movimiento_nuevo = self._detector.actualizar(
            muestra.tiempo, muestra.velocidad)
        # Ingesta inteligente: las muestras con el robot parado se descartan
        if not en_movimiento:
            return

        self._publicar(mensaje.header.frame_id, muestra, self._etiqueta(movimiento_nuevo))

    def _etiqueta(self, movimiento_nuevo: bool) -> str:
        """Devuelve el nombre de la trayectoria a la que pertenece la muestra actual."""
        if self._trayectoria_activa:
            return self._trayectoria_activa
        if movimiento_nuevo or self._etiqueta_movimiento_libre is None:
            self._contador_movimientos_libres += 1
            self._etiqueta_movimiento_libre = (
                f'{self._prefijo_movimiento_libre}_{self._contador_movimientos_libres:02d}')
        return self._etiqueta_movimiento_libre

    def _tiempo_del_mensaje(self, mensaje: JointState) -> float:
        """Marca de tiempo del mensaje en segundos.

        Si el publicador no rellenó la cabecera se usa la hora actual del reloj del
        nodo (tiempo de simulación si use_sim_time está activo).
        """
        sello = mensaje.header.stamp
        if sello.sec == 0 and sello.nanosec == 0:
            return self.get_clock().now().nanoseconds / NANOSEGUNDOS_POR_SEGUNDO
        return Time.from_msg(sello).nanoseconds / NANOSEGUNDOS_POR_SEGUNDO

    def _publicar(self, sistema_referencia: str, muestra: MuestraCinematica,
                  trayectoria: str) -> None:
        """Empaqueta la muestra en un EstadoCinematico y lo publica."""
        salida = EstadoCinematico()
        # La muestra estimada corresponde al centro de la ventana de derivación, así que
        # su marca de tiempo es la de esa lectura y no la del último mensaje recibido.
        salida.header.stamp = Time(
            nanoseconds=round(muestra.tiempo * NANOSEGUNDOS_POR_SEGUNDO)).to_msg()
        salida.header.frame_id = sistema_referencia
        salida.trayectoria = trayectoria
        salida.nombres = self._articulaciones
        salida.posicion = list(muestra.posicion)
        salida.velocidad = list(muestra.velocidad)
        salida.aceleracion = list(muestra.aceleracion)
        self._publicador.publish(salida)


def main(args: Optional[List[str]] = None) -> None:
    """Punto de entrada del nodo."""
    rclpy.init(args=args)
    nodo = CalculadorCinematico()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
