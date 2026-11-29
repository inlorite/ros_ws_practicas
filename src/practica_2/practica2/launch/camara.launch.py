"""Requisito 1: publica las imágenes de la cámara con usb_cam y las muestra.

La cámara se lanza en el espacio de nombres "usb_cam", así que publica en
/usb_cam/image_raw y /usb_cam/camera_info.

Argumentos:
    dispositivo (/dev/video0): dispositivo de vídeo de la cámara.
    mostrar (true): abrir rqt_image_view con la imagen de la cámara.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ESPACIO_NOMBRES = 'usb_cam'
TOPICO_IMAGEN = '/usb_cam/image_raw'


def generate_launch_description() -> LaunchDescription:
    """Construye la descripción del lanzamiento."""
    parametros_camara = PathJoinSubstitution(
        [FindPackageShare('practica2'), 'config', 'camara.yaml'])

    camara = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='camara',
        namespace=ESPACIO_NOMBRES,
        parameters=[parametros_camara,
                    {'video_device': LaunchConfiguration('dispositivo')}],
        output='screen',
    )

    visor = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='visor_imagen',
        arguments=[TOPICO_IMAGEN],
        output='screen',
        condition=IfCondition(LaunchConfiguration('mostrar')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('dispositivo', default_value='/dev/video0',
                              description='Dispositivo de vídeo de la cámara'),
        DeclareLaunchArgument('mostrar', default_value='true',
                              description='Mostrar la imagen con rqt_image_view'),
        camara,
        visor,
    ])
