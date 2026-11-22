"""Cálculo de la cinemática articular (velocidad y aceleración) y detección de movimiento.

Este módulo no depende de ROS: trabaja con tiempos en segundos y listas de números,
por lo que puede probarse de forma aislada con tests unitarios.
"""

from collections import deque
from dataclasses import dataclass
from typing import Deque, List, Optional, Sequence, Tuple

import numpy as np

# Se ajusta una parábola q(t) = c0 + c1·t + c2·t² : velocidad = c1, aceleración = 2·c2
GRADO_POLINOMIO = 2
TAMANO_MINIMO_VENTANA = GRADO_POLINOMIO + 1


@dataclass(frozen=True)
class MuestraCinematica:
    """Estado cinemático completo de las articulaciones en un instante."""

    tiempo: float
    posicion: Tuple[float, ...]
    velocidad: Tuple[float, ...]
    aceleracion: Tuple[float, ...]


class EstimadorCinematico:
    """Estima velocidad y aceleración articulares a partir de las posiciones.

    /joint_states solo aporta posiciones fiables (en simulación la velocidad publicada
    puede ser nula y la aceleración no se publica nunca), así que ambas se obtienen
    derivando numéricamente. Derivar muestra a muestra (cada ~2 ms) amplifica muchísimo
    el ruido de las marcas de tiempo y de las posiciones, y al derivar dos veces la
    aceleración queda enterrada en él.

    Por eso se usa un ajuste local por mínimos cuadrados (filtro de Savitzky-Golay con
    marcas de tiempo reales): para cada ventana de N muestras consecutivas se ajusta
    una parábola a la posición de cada articulación y se evalúan sus derivadas en la
    muestra central. El resultado sale con un retraso de N/2 muestras, que no importa
    porque los datos se registran para analizarlos después.
    """

    def __init__(self, tamano_ventana: int) -> None:
        """Crea el estimador.

        Args:
            tamano_ventana: Número de muestras de cada ajuste (impar y mayor que 2).
                Más muestras suavizan más el ruido pero también los cambios bruscos.

        Raises:
            ValueError: Si el tamaño de ventana no es válido.
        """
        if tamano_ventana < TAMANO_MINIMO_VENTANA or tamano_ventana % 2 == 0:
            raise ValueError(
                f'La ventana debe ser impar y de al menos {TAMANO_MINIMO_VENTANA} muestras')
        self._indice_central = tamano_ventana // 2
        self._tiempos: Deque[float] = deque(maxlen=tamano_ventana)
        self._posiciones: Deque[List[float]] = deque(maxlen=tamano_ventana)

    def actualizar(self, tiempo: float,
                   posicion: Sequence[float]) -> Optional[MuestraCinematica]:
        """Incorpora una nueva lectura de posiciones y estima la cinemática.

        Args:
            tiempo: Marca de tiempo de la lectura [s].
            posicion: Posición de cada articulación [rad].

        Returns:
            El estado cinemático de la muestra central de la ventana, o None si aún no
            hay suficientes lecturas o la lectura no es posterior a la anterior.
        """
        # Mensajes repetidos o desordenados harían el ajuste incorrecto: se descartan
        if self._tiempos and tiempo <= self._tiempos[-1]:
            return None
        self._tiempos.append(tiempo)
        self._posiciones.append([float(valor) for valor in posicion])
        if len(self._tiempos) < self._tiempos.maxlen:
            return None

        tiempos = np.array(self._tiempos)
        # Matriz de posiciones: una fila por lectura y una columna por articulación
        posiciones = np.array(self._posiciones)
        tiempo_central = tiempos[self._indice_central]

        # Centrar los tiempos en la muestra central hace que las derivadas en ese punto
        # sean directamente los coeficientes del polinomio (y mejora la precisión numérica).
        matriz = np.vander(tiempos - tiempo_central, GRADO_POLINOMIO + 1, increasing=True)
        coeficientes = np.linalg.lstsq(matriz, posiciones, rcond=None)[0]

        return MuestraCinematica(
            tiempo=float(tiempo_central),
            posicion=tuple(posiciones[self._indice_central].tolist()),
            velocidad=tuple(coeficientes[1].tolist()),
            aceleracion=tuple((2.0 * coeficientes[2]).tolist()),
        )


class DetectorMovimiento:
    """Decide si el robot se está moviendo y cuándo empieza un movimiento nuevo.

    Se considera que el robot se mueve cuando alguna articulación supera el umbral de
    velocidad. Además, para poder separar movimientos consecutivos, se marca el inicio
    de un movimiento nuevo solo si antes el robot ha estado parado al menos
    `tiempo_minimo_parado` segundos; así las paradas breves entre los tramos de una
    misma trayectoria no la parten en varias.
    """

    def __init__(self, umbral_velocidad: float, tiempo_minimo_parado: float) -> None:
        """Configura el detector.

        Args:
            umbral_velocidad: Velocidad articular mínima para considerar movimiento [rad/s].
            tiempo_minimo_parado: Tiempo parado que separa dos movimientos distintos [s].
        """
        self._umbral_velocidad = umbral_velocidad
        self._tiempo_minimo_parado = tiempo_minimo_parado
        self._ultimo_tiempo_en_movimiento: Optional[float] = None

    def actualizar(self, tiempo: float, velocidad: Sequence[float]) -> Tuple[bool, bool]:
        """Evalúa una muestra de velocidades.

        Args:
            tiempo: Marca de tiempo de la muestra [s].
            velocidad: Velocidad de cada articulación [rad/s].

        Returns:
            Tupla (en_movimiento, movimiento_nuevo).
        """
        en_movimiento = max(abs(valor) for valor in velocidad) > self._umbral_velocidad
        if not en_movimiento:
            return False, False

        movimiento_nuevo = (
            self._ultimo_tiempo_en_movimiento is None
            or tiempo - self._ultimo_tiempo_en_movimiento >= self._tiempo_minimo_parado
        )
        self._ultimo_tiempo_en_movimiento = tiempo
        return True, movimiento_nuevo


def ordenar_por_nombre(nombres_deseados: Sequence[str], nombres: Sequence[str],
                       valores: Sequence[float]) -> Optional[List[float]]:
    """Reordena `valores` (indexados por `nombres`) según `nombres_deseados`.

    /joint_states no garantiza ningún orden de las articulaciones y además lo publican
    varios nodos (el brazo y la pinza), cada uno con sus propias articulaciones.

    Returns:
        Los valores en el orden pedido, o None si falta alguna articulación.
    """
    indice_por_nombre = {nombre: indice for indice, nombre in enumerate(nombres)}
    if len(valores) < len(nombres) or not all(n in indice_por_nombre for n in nombres_deseados):
        return None
    return [float(valores[indice_por_nombre[nombre]]) for nombre in nombres_deseados]
