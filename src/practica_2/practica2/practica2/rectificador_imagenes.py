"""Nodo que aplica la calibración de la cámara a sus imágenes con OpenCV.

Recibe las imágenes de usb_cam, las convierte a OpenCV con cv_bridge, corrige la
distorsión de la lente con los parámetros obtenidos con camera_calibration y publica
el resultado. Opcionalmente muestra la imagen original y la rectificada lado a lado.
"""

from pathlib import Path
from typing import List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
import numpy as np
from practica2.calibracion import MapasRectificacion, ParametrosCalibracion, rectificar
from practica2.topicos import TOPICO_IMAGEN_CAMARA, TOPICO_IMAGEN_RECTIFICADA
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

PAQUETE = 'practica2'
NOMBRE_FICHERO_CALIBRACION = 'calibracion_camara.yaml'
TITULO_VENTANA = 'Original (izquierda) | Rectificada (derecha)'
# Rótulos sobre la imagen comparativa
POSICION_ROTULO = (10, 30)  # [px]
ESCALA_ROTULO = 0.8
COLOR_ROTULO = (0, 255, 0)  # BGR
GROSOR_ROTULO = 2
ESPERA_VENTANA_MS = 1  # Tiempo que cv2.waitKey deja a la ventana para redibujarse


class RectificadorImagenes(Node):
    """Corrige la distorsión de las imágenes de la cámara y las publica."""

    def __init__(self) -> None:
        """Carga la calibración y crea el suscriptor y el publicador.

        Raises:
            FileNotFoundError: Si no existe el fichero de calibración.
            ValueError: Si el fichero de calibración no es válido.
        """
        super().__init__('rectificador_imagenes')

        topico_imagen: str = self.declare_parameter('topico_imagen', TOPICO_IMAGEN_CAMARA).value
        topico_salida: str = self.declare_parameter(
            'topico_salida', TOPICO_IMAGEN_RECTIFICADA).value
        ruta_calibracion = Path(self.declare_parameter(
            'archivo_calibracion', self._ruta_calibracion_por_defecto()).value).expanduser()
        self._alpha: float = self.declare_parameter('alpha', 0.0).value
        self._mostrar_ventana: bool = self.declare_parameter('mostrar_ventana', True).value

        self._calibracion = ParametrosCalibracion.desde_yaml(ruta_calibracion)
        self._puente = CvBridge()
        # Las tablas de rectificación dependen del tamaño de imagen: se calculan con la
        # primera imagen recibida y se reutilizan mientras el tamaño no cambie.
        self._mapas: Optional[MapasRectificacion] = None
        self._tamano_mapas: Optional[Tuple[int, int]] = None

        self._publicador = self.create_publisher(Image, topico_salida, qos_profile_sensor_data)
        self.create_subscription(
            Image, topico_imagen, self._al_recibir_imagen, qos_profile_sensor_data)
        self.get_logger().info(
            f'Calibración cargada de {ruta_calibracion} '
            f'({self._calibracion.ancho}x{self._calibracion.alto} px, '
            f'modelo {self._calibracion.modelo_distorsion}). '
            f'Rectificando {topico_imagen} -> {topico_salida}')

    def cerrar(self) -> None:
        """Cierra la ventana de visualización (si la hay) y destruye el nodo."""
        if self._mostrar_ventana:
            cv2.destroyAllWindows()
        self.destroy_node()

    def _al_recibir_imagen(self, mensaje: Image) -> None:
        """Rectifica cada imagen recibida y publica el resultado."""
        original = self._puente.imgmsg_to_cv2(mensaje, desired_encoding='bgr8')
        rectificada = rectificar(original, self._mapas_para(original))

        # Se conserva la cabecera para mantener la marca de tiempo y el frame original
        salida = self._puente.cv2_to_imgmsg(rectificada, encoding='bgr8', header=mensaje.header)
        self._publicador.publish(salida)

        if self._mostrar_ventana:
            self._mostrar(original, rectificada)

    def _mapas_para(self, imagen: np.ndarray) -> MapasRectificacion:
        """Devuelve las tablas de rectificación para el tamaño de la imagen."""
        alto, ancho = imagen.shape[:2]
        if self._tamano_mapas != (ancho, alto):
            if not self._calibracion.coincide_tamano(ancho, alto):
                self.get_logger().warning(
                    f'Las imágenes son de {ancho}x{alto} px pero la calibración es de '
                    f'{self._calibracion.ancho}x{self._calibracion.alto} px: se escala la '
                    'matriz de la cámara. Lo correcto es calibrar a la misma resolución.')
            self._mapas = self._calibracion.calcular_mapas(ancho, alto, self._alpha)
            self._tamano_mapas = (ancho, alto)
        return self._mapas

    @staticmethod
    def _mostrar(original: np.ndarray, rectificada: np.ndarray) -> None:
        """Muestra la imagen original y la rectificada una junto a otra."""
        comparacion = np.hstack([original, rectificada])
        cv2.putText(comparacion, 'Original', POSICION_ROTULO, cv2.FONT_HERSHEY_SIMPLEX,
                    ESCALA_ROTULO, COLOR_ROTULO, GROSOR_ROTULO)
        posicion_rotulo_derecha = (original.shape[1] + POSICION_ROTULO[0], POSICION_ROTULO[1])
        cv2.putText(comparacion, 'Rectificada', posicion_rotulo_derecha,
                    cv2.FONT_HERSHEY_SIMPLEX, ESCALA_ROTULO, COLOR_ROTULO, GROSOR_ROTULO)
        cv2.imshow(TITULO_VENTANA, comparacion)
        cv2.waitKey(ESPERA_VENTANA_MS)

    @staticmethod
    def _ruta_calibracion_por_defecto() -> str:
        """Fichero de calibración instalado con el paquete (config/)."""
        return str(Path(get_package_share_directory(PAQUETE)) / 'config'
                   / NOMBRE_FICHERO_CALIBRACION)


def main(args: Optional[List[str]] = None) -> None:
    """Punto de entrada del nodo."""
    rclpy.init(args=args)
    try:
        nodo = RectificadorImagenes()
    except (FileNotFoundError, ValueError) as error:
        get_logger('rectificador_imagenes').fatal(
            f'No se puede cargar la calibración: {error}. Calibra la cámara primero '
            '(ver README de la práctica 2) o indica el fichero con el parámetro '
            'archivo_calibracion.')
        rclpy.try_shutdown()
        return

    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.cerrar()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
