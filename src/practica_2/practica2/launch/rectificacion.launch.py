"""Requisito 4: aplica la calibración a la imagen de la cámara con OpenCV.

Requiere la cámara en marcha (camara.launch.py). Publica /usb_cam/image_rect y
muestra la imagen original y la rectificada lado a lado.

Argumentos:
    archivo_calibracion: YAML de la calibración. Por defecto, el
        config/calibracion_camara.yaml instalado con el paquete.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PAQUETE = 'practica2'


def generate_launch_description() -> LaunchDescription:
    """Construye la descripción del lanzamiento."""
    directorio_config = Path(get_package_share_directory(PAQUETE)) / 'config'

    rectificador = Node(
        package=PAQUETE,
        executable='rectificador_imagenes',
        parameters=[str(directorio_config / 'parametros.yaml'),
                    {'archivo_calibracion': LaunchConfiguration('archivo_calibracion')}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'archivo_calibracion',
            default_value=str(directorio_config / 'calibracion_camara.yaml'),
            description='Fichero YAML con la calibración de la cámara'),
        rectificador,
    ])
