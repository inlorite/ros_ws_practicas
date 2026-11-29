"""Lectura de los parámetros de calibración de la cámara y cálculo de la rectificación.

Los parámetros se leen del fichero YAML que genera el paquete `camera_calibration`
(`ost.yaml`, dentro de /tmp/calibrationdata.tar.gz al pulsar SAVE), que sigue el
formato estándar de `sensor_msgs/CameraInfo` de ROS.
"""

from dataclasses import dataclass
from pathlib import Path
from typing import Tuple

import cv2
import numpy as np
import yaml

# Modelos de distorsión de ROS que se corrigen con el modelo estándar de OpenCV
# (5 coeficientes en plumb_bob y 8 en rational_polynomial)
MODELOS_ESTANDAR = ('plumb_bob', 'rational_polynomial')
# Modelo de las lentes de ojo de pez (opción "fisheye" del calibrador): se corrige con
# el módulo cv2.fisheye y usa 4 coeficientes
MODELO_OJO_DE_PEZ = 'equidistant'
COEFICIENTES_OJO_DE_PEZ = 4
MODELOS_SOPORTADOS = MODELOS_ESTANDAR + (MODELO_OJO_DE_PEZ,)
FILAS_MATRIZ_CAMARA = 3
COLUMNAS_MATRIZ_CAMARA = 3


@dataclass(frozen=True)
class MapasRectificacion:
    """Tablas de correspondencia de píxeles que usa cv2.remap para rectificar."""

    mapa_x: np.ndarray
    mapa_y: np.ndarray
    matriz_camara_rectificada: np.ndarray


@dataclass(frozen=True)
class ParametrosCalibracion:
    """Parámetros intrínsecos de la cámara obtenidos en la calibración."""

    ancho: int
    alto: int
    matriz_camara: np.ndarray
    coeficientes_distorsion: np.ndarray
    modelo_distorsion: str

    @classmethod
    def desde_yaml(cls, ruta: Path) -> 'ParametrosCalibracion':
        """Lee los parámetros del YAML generado por camera_calibration.

        Args:
            ruta: Ruta del fichero (p. ej. el ost.yaml de la calibración).

        Returns:
            Los parámetros de calibración.

        Raises:
            FileNotFoundError: Si el fichero no existe.
            ValueError: Si el contenido no es una calibración válida o el modelo de
                distorsión no está soportado.
        """
        with Path(ruta).open() as fichero:
            datos = yaml.safe_load(fichero)
        try:
            modelo = datos['distortion_model']
            matriz_camara = np.array(datos['camera_matrix']['data'], dtype=np.float64)
            coeficientes = np.array(datos['distortion_coefficients']['data'], dtype=np.float64)
            ancho, alto = int(datos['image_width']), int(datos['image_height'])
        except (KeyError, TypeError) as error:
            raise ValueError(f'{ruta} no es un fichero de calibración válido: {error}') from error

        if modelo not in MODELOS_SOPORTADOS:
            raise ValueError(f'Modelo de distorsión "{modelo}" no soportado '
                             f'(se admiten: {", ".join(MODELOS_SOPORTADOS)})')
        return cls(
            ancho=ancho,
            alto=alto,
            matriz_camara=matriz_camara.reshape(FILAS_MATRIZ_CAMARA, COLUMNAS_MATRIZ_CAMARA),
            coeficientes_distorsion=coeficientes,
            modelo_distorsion=modelo,
        )

    def calcular_mapas(self, ancho: int, alto: int, alpha: float) -> MapasRectificacion:
        """Precalcula la rectificación para imágenes de un tamaño dado.

        Calcular las tablas una sola vez y aplicarlas después con cv2.remap es mucho
        más rápido que llamar a cv2.undistort en cada imagen.

        Args:
            ancho: Ancho de las imágenes a rectificar [px].
            alto: Alto de las imágenes a rectificar [px].
            alpha: 0 recorta la imagen para que no aparezcan zonas negras sin
                información; 1 conserva todos los píxeles originales (con bordes negros).

        Returns:
            Las tablas de rectificación y la nueva matriz de la cámara.
        """
        matriz_camara = self._matriz_para_tamano(ancho, alto)
        tamano = (ancho, alto)
        if self.modelo_distorsion == MODELO_OJO_DE_PEZ:
            return self._mapas_ojo_de_pez(matriz_camara, tamano, alpha)

        matriz_rectificada, _ = cv2.getOptimalNewCameraMatrix(
            matriz_camara, self.coeficientes_distorsion, tamano, alpha, tamano)
        mapa_x, mapa_y = cv2.initUndistortRectifyMap(
            matriz_camara, self.coeficientes_distorsion, None, matriz_rectificada, tamano,
            cv2.CV_32FC1)
        return MapasRectificacion(mapa_x, mapa_y, matriz_rectificada)

    def coincide_tamano(self, ancho: int, alto: int) -> bool:
        """Indica si las imágenes tienen la resolución con la que se calibró."""
        return (ancho, alto) == (self.ancho, self.alto)

    def _mapas_ojo_de_pez(self, matriz_camara: np.ndarray, tamano: Tuple[int, int],
                          alpha: float) -> MapasRectificacion:
        """Tablas de rectificación para una lente de ojo de pez (modelo equidistant).

        El parámetro `balance` de cv2.fisheye cumple la misma función que `alpha` en el
        modelo estándar: 0 recorta los bordes sin información y 1 los conserva.
        """
        coeficientes = self.coeficientes_distorsion[:COEFICIENTES_OJO_DE_PEZ].reshape(-1, 1)
        sin_rotacion = np.eye(FILAS_MATRIZ_CAMARA)
        matriz_rectificada = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
            matriz_camara, coeficientes, tamano, sin_rotacion, balance=alpha)
        mapa_x, mapa_y = cv2.fisheye.initUndistortRectifyMap(
            matriz_camara, coeficientes, sin_rotacion, matriz_rectificada, tamano,
            cv2.CV_32FC1)
        return MapasRectificacion(mapa_x, mapa_y, matriz_rectificada)

    def _matriz_para_tamano(self, ancho: int, alto: int) -> np.ndarray:
        """Matriz de la cámara adaptada a otra resolución.

        La focal y el punto principal se expresan en píxeles, así que si la cámara
        emite a otra resolución (con el mismo encuadre) basta con escalarlos.
        """
        escala_x = ancho / self.ancho
        escala_y = alto / self.alto
        return np.diag([escala_x, escala_y, 1.0]) @ self.matriz_camara


def rectificar(imagen: np.ndarray, mapas: MapasRectificacion) -> np.ndarray:
    """Corrige la distorsión de una imagen con las tablas precalculadas."""
    return cv2.remap(imagen, mapas.mapa_x, mapas.mapa_y, interpolation=cv2.INTER_LINEAR)
