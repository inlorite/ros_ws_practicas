"""Requisito 3: calibra la cámara con el paquete camera_calibration.

Requiere la cámara en marcha (camara.launch.py) y un tablero de ajedrez impreso.

Argumentos:
    tablero (8x6): esquinas interiores del tablero (columnas x filas). Un tablero de
        9x7 casillas tiene 8x6 esquinas interiores.
    cuadro (0.025): lado de cada casilla del tablero [m].
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOPICO_IMAGEN = '/usb_cam/image_raw'
# Servicio de usb_cam donde el botón COMMIT del calibrador guarda la calibración
SERVICIO_INFO_CAMARA = '/usb_cam/camara/set_camera_info'


def generate_launch_description() -> LaunchDescription:
    """Construye la descripción del lanzamiento."""
    calibrador = Node(
        package='camera_calibration',
        executable='cameracalibrator',
        name='calibrador',
        arguments=['--size', LaunchConfiguration('tablero'),
                   '--square', LaunchConfiguration('cuadro'),
                   # No bloquearse esperando el servicio (p. ej. con la cámara simulada)
                   '--no-service-check'],
        remappings=[('image', TOPICO_IMAGEN),
                    ('camera/set_camera_info', SERVICIO_INFO_CAMARA)],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('tablero', default_value='8x6',
                              description='Esquinas interiores del tablero (columnas x filas)'),
        DeclareLaunchArgument('cuadro', default_value='0.025',
                              description='Lado de cada casilla del tablero [m]'),
        calibrador,
    ])
