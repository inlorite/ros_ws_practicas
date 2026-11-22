"""Generación de las poses que forman las trayectorias cartesianas de la práctica.

Todas las trayectorias empiezan y terminan en la pose inicial y mantienen constante
la orientación del efector final: solo cambia su posición.
"""

import copy
from math import cos, sin, tau
from typing import List

from geometry_msgs.msg import Pose


def desplazar(pose: Pose, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> Pose:
    """Devuelve una copia de `pose` trasladada (dx, dy, dz) metros."""
    nueva = copy.deepcopy(pose)
    nueva.position.x += dx
    nueva.position.y += dy
    nueva.position.z += dz
    return nueva


def generar_cuadrado(pose_inicial: Pose, lado: float) -> List[Pose]:
    """Esquinas de un cuadrado en el plano vertical YZ que empieza en `pose_inicial`.

    Recorrer las esquinas con movimientos cartesianos da cuatro tramos lineales.
    Se baja primero para alejarse de los límites de alcance del brazo.

    Args:
        pose_inicial: Primera esquina (y última, para cerrar el cuadrado).
        lado: Longitud del lado [m].
    """
    return [
        desplazar(pose_inicial, dz=-lado),
        desplazar(pose_inicial, dy=lado, dz=-lado),
        desplazar(pose_inicial, dy=lado),
        copy.deepcopy(pose_inicial),
    ]


def generar_circunferencia(pose_inicial: Pose, radio: float,
                           numero_puntos: int) -> List[Pose]:
    """Puntos de una circunferencia horizontal (plano XY) que pasa por `pose_inicial`.

    El centro se sitúa a `radio` metros de la pose inicial en el eje X, de forma que la
    circunferencia empieza y termina en ella sin necesidad de un movimiento previo.
    MoveIt une los puntos con tramos rectos muy cortos, así que con suficientes puntos
    el resultado es, a efectos prácticos, un movimiento circular.

    Args:
        pose_inicial: Punto de inicio y fin de la circunferencia.
        radio: Radio [m].
        numero_puntos: Número de divisiones de la vuelta completa.
    """
    poses = []
    for indice in range(1, numero_puntos + 1):
        angulo = tau * indice / numero_puntos
        # En angulo = 0 el punto coincide con la pose inicial
        poses.append(desplazar(pose_inicial,
                               dx=radio * (cos(angulo) - 1.0),
                               dy=radio * sin(angulo)))
    return poses
