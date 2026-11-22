"""Lanza los nodos de la práctica 1 (la simulación del robot se lanza aparte).

Argumentos:
    ejecutar_trayectorias (true): si es true, el robot recorre las tres trayectorias y,
        al terminar, se cierran todos los nodos. Si es false, solo se registran los
        movimientos que se hagan manualmente (p. ej. desde RViz).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Construye la descripción del lanzamiento."""
    parametros = PathJoinSubstitution(
        [FindPackageShare('practica1'), 'config', 'parametros.yaml'])
    ejecutar_trayectorias = LaunchConfiguration('ejecutar_trayectorias')

    calculador = Node(package='practica1', executable='calculador_cinematico',
                      parameters=[parametros], output='screen')
    registrador = Node(package='practica1', executable='registrador_datos',
                       parameters=[parametros], output='screen')
    ejecutor = Node(package='practica1', executable='ejecutor_trayectorias',
                    parameters=[parametros], output='screen',
                    condition=IfCondition(ejecutar_trayectorias))

    # Al acabar las trayectorias se cierra todo para que el registrador guarde los CSV
    cierre_al_terminar = RegisterEventHandler(
        OnProcessExit(target_action=ejecutor,
                      on_exit=[EmitEvent(event=Shutdown(reason='Trayectorias terminadas'))]),
        condition=IfCondition(ejecutar_trayectorias))

    return LaunchDescription([
        DeclareLaunchArgument('ejecutar_trayectorias', default_value='true',
                              description='Ejecutar las tres trayectorias de la práctica'),
        calculador,
        registrador,
        ejecutor,
        cierre_al_terminar,
    ])
