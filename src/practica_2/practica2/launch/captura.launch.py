"""Requisito 2: captura y guarda 10 imágenes diferentes de la cámara.

Requiere la cámara en marcha (camara.launch.py). Termina al completar la serie.
"""

from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Construye la descripción del lanzamiento."""
    parametros = PathJoinSubstitution([FindPackageShare('practica2'), 'config', 'parametros.yaml'])
    capturador = Node(package='practica2', executable='capturador_imagenes',
                      parameters=[parametros], output='screen')

    return LaunchDescription([
        capturador,
        RegisterEventHandler(OnProcessExit(
            target_action=capturador,
            on_exit=[EmitEvent(event=Shutdown(reason='Serie de imágenes completada'))])),
    ])
