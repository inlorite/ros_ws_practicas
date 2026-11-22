"""Nodo suscriptor que captura y guarda una serie de imágenes distintas de la cámara.

Recibe las imágenes que publica usb_cam, las convierte a OpenCV con cv_bridge y
guarda las N primeras (10 por defecto) que sean diferentes de todas las ya
guardadas. Al completar la serie, el nodo termina.
"""

from datetime import datetime
from pathlib import Path
from typing import List, Optional

import cv2
from cv_bridge import CvBridge
import numpy as np
from practica2.comparacion_imagenes import calcular_firma, diferencia_media
from practica2.topicos import TOPICO_IMAGEN_CAMARA
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import Image

DIRECTORIO_SALIDA_POR_DEFECTO = '~/ros_workspace/resultados/practica2/imagenes'
FORMATO_NOMBRE_SESION = '%Y-%m-%d_%H-%M-%S'
NANOSEGUNDOS_POR_SEGUNDO = 1e9


class CapturadorImagenes(Node):
    """Guarda en disco una serie de imágenes de la cámara diferentes entre sí."""

    def __init__(self) -> None:
        """Declara los parámetros, prepara la carpeta de salida y se suscribe."""
        super().__init__('capturador_imagenes')

        topico_imagen: str = self.declare_parameter('topico_imagen', TOPICO_IMAGEN_CAMARA).value
        self._numero_imagenes: int = self.declare_parameter('numero_imagenes', 10).value
        # Diferencia media de intensidad (0-255) a partir de la cual dos imágenes se
        # consideran distintas
        self._umbral_diferencia: float = self.declare_parameter('umbral_diferencia', 8.0).value
        # Tiempo mínimo entre capturas [s]: da tiempo a cambiar la escena entre fotos
        self._intervalo_minimo: float = self.declare_parameter('intervalo_minimo', 0.5).value
        directorio_base = Path(self.declare_parameter(
            'directorio_salida', DIRECTORIO_SALIDA_POR_DEFECTO).value).expanduser()

        # Cada ejecución guarda su serie en una carpeta propia
        self._directorio_sesion = directorio_base / datetime.now().strftime(FORMATO_NOMBRE_SESION)
        self._directorio_sesion.mkdir(parents=True, exist_ok=True)

        self._puente = CvBridge()
        self._firmas_guardadas: List[np.ndarray] = []
        self._tiempo_ultima_captura: Optional[Time] = None
        # Se completa al guardar la última imagen; main() espera a que ocurra
        self.serie_completada = Future()

        self.create_subscription(
            Image, topico_imagen, self._al_recibir_imagen, qos_profile_sensor_data)
        self.get_logger().info(
            f'Esperando imágenes en {topico_imagen}: se guardarán {self._numero_imagenes} '
            f'imágenes diferentes en {self._directorio_sesion}')

    def _al_recibir_imagen(self, mensaje: Image) -> None:
        """Decide si la imagen recibida se guarda."""
        if self.serie_completada.done() or not self._ha_pasado_intervalo():
            return

        imagen = self._puente.imgmsg_to_cv2(mensaje, desired_encoding='bgr8')
        firma = calcular_firma(imagen)
        if not self._es_diferente(firma):
            return

        self._guardar(imagen, firma)
        if len(self._firmas_guardadas) >= self._numero_imagenes:
            self.get_logger().info(f'Serie completa en {self._directorio_sesion}')
            self.serie_completada.set_result(len(self._firmas_guardadas))

    def _ha_pasado_intervalo(self) -> bool:
        """Indica si ha pasado el intervalo mínimo desde la última captura."""
        if self._tiempo_ultima_captura is None:
            return True
        transcurrido = self.get_clock().now() - self._tiempo_ultima_captura
        return transcurrido.nanoseconds / NANOSEGUNDOS_POR_SEGUNDO >= self._intervalo_minimo

    def _es_diferente(self, firma: np.ndarray) -> bool:
        """Comprueba que la imagen difiere de todas las ya guardadas (no solo de la última)."""
        return all(diferencia_media(firma, guardada) >= self._umbral_diferencia
                   for guardada in self._firmas_guardadas)

    def _guardar(self, imagen: np.ndarray, firma: np.ndarray) -> None:
        """Escribe la imagen en disco y la registra como guardada."""
        numero = len(self._firmas_guardadas) + 1
        ruta = self._directorio_sesion / f'imagen_{numero:02d}.png'
        if not cv2.imwrite(str(ruta), imagen):
            self.get_logger().error(f'No se ha podido escribir {ruta}')
            return
        self._firmas_guardadas.append(firma)
        self._tiempo_ultima_captura = self.get_clock().now()
        self.get_logger().info(f'Imagen {numero}/{self._numero_imagenes} guardada: {ruta.name}')


def main(args: Optional[List[str]] = None) -> None:
    """Punto de entrada: captura la serie de imágenes y termina."""
    rclpy.init(args=args)
    nodo = CapturadorImagenes()
    try:
        rclpy.spin_until_future_complete(nodo, nodo.serie_completada)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
