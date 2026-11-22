"""Comparación rápida de imágenes para decidir si dos capturas son diferentes."""

import cv2
import numpy as np

# Las imágenes se comparan reducidas: así el ruido del sensor (píxeles sueltos que
# cambian entre fotogramas de una escena quieta) apenas influye y el cálculo es rápido.
ANCHO_FIRMA = 80  # [px]
ALTO_FIRMA = 60  # [px]


def calcular_firma(imagen: np.ndarray) -> np.ndarray:
    """Versión reducida y en escala de grises de una imagen BGR, para compararla.

    Args:
        imagen: Imagen BGR de OpenCV.

    Returns:
        Matriz ALTO_FIRMA x ANCHO_FIRMA de intensidades (float32, de 0 a 255).
    """
    gris = cv2.cvtColor(imagen, cv2.COLOR_BGR2GRAY)
    reducida = cv2.resize(gris, (ANCHO_FIRMA, ALTO_FIRMA), interpolation=cv2.INTER_AREA)
    return reducida.astype(np.float32)


def diferencia_media(firma_a: np.ndarray, firma_b: np.ndarray) -> float:
    """Diferencia absoluta media de intensidad entre dos firmas (de 0 a 255)."""
    return float(np.mean(np.abs(firma_a - firma_b)))
