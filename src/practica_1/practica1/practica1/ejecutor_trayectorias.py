"""Nodo que ejecuta las tres trayectorias de la práctica: articular, lineal y circular.

Antes de cada trayectoria publica su nombre en /trayectoria_activa para que el
calculador etiquete las muestras y el registrador las guarde en un CSV propio; al
terminarla publica una cadena vacía.
"""

from math import pi
import time
from typing import Callable, List, Optional

from practica1.comun import NODO_CALCULADOR, NODO_EJECUTOR, NODO_REGISTRADOR
from practica1.comun import QOS_TRAYECTORIA_ACTIVA, TOPICO_ESTADO_CINEMATICO
from practica1.comun import TOPICO_ESTADOS_ARTICULACIONES, TOPICO_TRAYECTORIA_ACTIVA
from practica1.control_robot import ControlRobot
from practica1.trayectorias import generar_circunferencia, generar_cuadrado
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

# Configuración articular en la que termina la trayectoria articular y de la que
# parten la lineal y la circular [rad]: brazo recogido con la herramienta hacia abajo.
POSICION_INICIAL = [0.0, -pi / 2, -pi / 2, -pi / 2, pi / 2, 0.0]

# Configuraciones que recorre la trayectoria articular [rad]: gira la base a un lado y
# a otro cambiando a la vez el resto de articulaciones y acaba en POSICION_INICIAL.
# Al ser movimientos articulares puede empezar desde cualquier postura del robot, por
# lo que no hace falta un movimiento previo (que quedaría registrado sin etiquetar).
POSICIONES_TRAYECTORIA_ARTICULAR = [
    [pi / 4, -1.3, -1.9, -1.5, pi / 2, pi / 4],
    [-pi / 4, -1.8, -1.2, -1.7, pi / 2, -pi / 4],
    POSICION_INICIAL,
]

TRAYECTORIA_ARTICULAR = 'trayectoria_1_articular'
TRAYECTORIA_LINEAL = 'trayectoria_2_lineal'
TRAYECTORIA_CIRCULAR = 'trayectoria_3_circular'
SIN_TRAYECTORIA = ''

# Suscripciones que deben existir antes de mover el robot para no perder datos:
# (nodo, topic). Un nodo recién arrancado tarda un tiempo en descubrir a los demás y,
# mientras tanto, los mensajes que se le envían se pierden.
SUSCRIPCIONES_REGISTRO = [
    (NODO_CALCULADOR, TOPICO_ESTADOS_ARTICULACIONES),
    (NODO_CALCULADOR, TOPICO_TRAYECTORIA_ACTIVA),
    (NODO_REGISTRADOR, TOPICO_ESTADO_CINEMATICO),
]
TIEMPO_MAXIMO_ESPERA_REGISTRO = 30.0  # [s]
PERIODO_COMPROBACION = 0.1  # [s]
# Margen para que, una vez visibles, el calculador y el registrador terminen de
# conectarse también entre ellos [s]
TIEMPO_ESTABILIZACION = 1.0


class EjecutorTrayectorias(ControlRobot):
    """Mueve el robot por las trayectorias de la práctica anunciando cuál está activa."""

    def __init__(self) -> None:
        """Lee los parámetros de las trayectorias y crea el publicador."""
        super().__init__(NODO_EJECUTOR)
        self._lado_cuadrado: float = self.declare_parameter('lado_cuadrado', 0.1).value
        self._radio_circunferencia: float = self.declare_parameter(
            'radio_circunferencia', 0.05).value
        self._puntos_circunferencia: int = self.declare_parameter(
            'puntos_circunferencia', 72).value
        # Pausa tras anunciar el inicio y antes de anunciar el fin de cada trayectoria.
        # El calculador entrega cada muestra con cierto retraso (media ventana de
        # derivación), así se garantiza que todas reciben el nombre correcto.
        self._margen_anuncio: float = self.declare_parameter('margen_anuncio', 0.5).value

        self._publicador_trayectoria = self.create_publisher(
            String, TOPICO_TRAYECTORIA_ACTIVA, QOS_TRAYECTORIA_ACTIVA)

    def ejecutar_todas(self) -> bool:
        """Ejecuta las tres trayectorias una detrás de otra.

        Cada trayectoria empieza donde termina la anterior y se detiene si una falla.

        Returns:
            True si todas las trayectorias se completan con éxito.
        """
        self._esperar_nodos_registro()
        trayectorias = [
            (TRAYECTORIA_ARTICULAR, self._trayectoria_articular),
            (TRAYECTORIA_LINEAL, self._trayectoria_lineal),
            (TRAYECTORIA_CIRCULAR, self._trayectoria_circular),
        ]
        return all(self._ejecutar(nombre, movimiento) for nombre, movimiento in trayectorias)

    def _ejecutar(self, nombre: str, movimiento: Callable[[], bool]) -> bool:
        """Ejecuta una trayectoria entre su anuncio de inicio y de fin."""
        self.get_logger().info(f'Inicio de {nombre}')
        self._publicar_trayectoria_activa(nombre)
        time.sleep(self._margen_anuncio)

        exito = movimiento()

        time.sleep(self._margen_anuncio)
        self._publicar_trayectoria_activa(SIN_TRAYECTORIA)
        if exito:
            self.get_logger().info(f'Fin de {nombre}')
        else:
            self.get_logger().error(f'Ha fallado {nombre}')
        return exito

    def _trayectoria_articular(self) -> bool:
        """Movimientos joint (interpolados en el espacio articular) por varias posiciones."""
        return all(self.mover_articulaciones(posicion)
                   for posicion in POSICIONES_TRAYECTORIA_ARTICULAR)

    def _trayectoria_lineal(self) -> bool:
        """Movimientos lineales del efector final recorriendo un cuadrado."""
        return self.mover_cartesiano(generar_cuadrado(self.pose_actual(), self._lado_cuadrado))

    def _trayectoria_circular(self) -> bool:
        """Movimiento circular del efector final (una vuelta completa)."""
        poses = generar_circunferencia(
            self.pose_actual(), self._radio_circunferencia, self._puntos_circunferencia)
        return self.mover_cartesiano(poses)

    def _esperar_nodos_registro(self) -> None:
        """Espera a que el calculador y el registrador estén escuchando.

        Si no aparecen en el tiempo máximo se avisa y se continúa igualmente, para
        que el ejecutor también pueda usarse solo.
        """
        self.get_logger().info('Esperando al calculador y al registrador...')
        limite = time.monotonic() + TIEMPO_MAXIMO_ESPERA_REGISTRO
        while not all(self._esta_suscrito(nodo, topico)
                      for nodo, topico in SUSCRIPCIONES_REGISTRO):
            if time.monotonic() > limite:
                self.get_logger().warning(
                    'El calculador o el registrador no están activos: no se guardarán datos')
                return
            time.sleep(PERIODO_COMPROBACION)
        time.sleep(TIEMPO_ESTABILIZACION)

    def _esta_suscrito(self, nodo: str, topico: str) -> bool:
        """Indica si el nodo `nodo` tiene una suscripción al topic `topico`."""
        return any(informacion.node_name == nodo
                   for informacion in self.get_subscriptions_info_by_topic(topico))

    def _publicar_trayectoria_activa(self, nombre: str) -> None:
        """Anuncia qué trayectoria se está ejecutando ('' si ninguna)."""
        self._publicador_trayectoria.publish(String(data=nombre))


def main(args: Optional[List[str]] = None) -> None:
    """Punto de entrada: ejecuta las trayectorias y termina."""
    # Sin el manejador de señales de rclpy, Ctrl+C llega como KeyboardInterrupt sin
    # invalidar antes el contexto de ROS, de modo que el nodo puede cerrarse en orden.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    ejecutor: Optional[EjecutorTrayectorias] = None
    try:
        # La construcción también va dentro del try: espera a MoveIt y puede
        # interrumpirse con Ctrl+C
        ejecutor = EjecutorTrayectorias()
        if ejecutor.ejecutar_todas():
            ejecutor.get_logger().info('Todas las trayectorias completadas')
    except KeyboardInterrupt:
        pass
    finally:
        if ejecutor is not None:
            ejecutor.cerrar()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
