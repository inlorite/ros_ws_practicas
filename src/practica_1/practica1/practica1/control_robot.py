"""Control del UR3e con MoveIt 2 a través de las acciones y servicios de move_group.

Adaptación del ejemplo `ejemplos/control_robot.py` proporcionado en la asignatura,
reducida a lo que necesita la práctica (un único robot, movimientos articulares y
cartesianos) y con el factor de velocidad configurable.
"""

import threading
import time
from typing import Dict, List, Optional, Sequence

from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.msg import PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from practica1.comun import ARTICULACIONES_UR3E, TOPICO_ESTADOS_ARTICULACIONES
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

SISTEMA_REFERENCIA = 'world'
GRUPO_PLANIFICACION = 'robot'
EFECTOR_FINAL = 'wrist_3_link'

# Planificación articular (OMPL)
INTENTOS_PLANIFICACION = 10
TIEMPO_MAXIMO_PLANIFICACION = 5.0  # [s]
TOLERANCIA_ARTICULAR = 0.001  # [rad]

# Planificación cartesiana: distancia máxima entre puntos interpolados [m]. Con un
# umbral de salto 0 se desactiva la comprobación de saltos bruscos en articulaciones.
PASO_CARTESIANO = 0.01
UMBRAL_SALTO_ARTICULAR = 0.0
FRACCION_COMPLETA = 1.0

# Suelo de la escena de planificación, para que MoveIt nunca planifique a través de él
DIMENSIONES_SUELO = (2.0, 2.0, 0.05)  # [m]
ALTURA_CENTRO_SUELO = -0.026  # [m]

PERIODO_ESPERA = 0.01  # [s]
# Tiempo máximo que el hilo de callbacks espera por iteración; limita lo que tarda
# en darse cuenta de que debe terminar [s]
PERIODO_ATENCION_CALLBACKS = 0.1
TIEMPO_ESPERA_TF = 5.0  # [s]


class ControlRobot(Node):
    """Nodo que mueve el robot mediante MoveIt 2 (move_group)."""

    def __init__(self, nombre_nodo: str = 'control_robot') -> None:
        """Conecta con MoveIt y espera a recibir el estado del robot.

        Args:
            nombre_nodo: Nombre del nodo de ROS.
        """
        super().__init__(nombre_nodo)
        self._factor_velocidad: float = self.declare_parameter('factor_velocidad', 0.2).value
        self._posiciones_articulares: Dict[str, float] = {}

        self.create_subscription(
            JointState, TOPICO_ESTADOS_ARTICULACIONES, self._al_recibir_estado, 10)
        self._buffer_tf = Buffer()
        self._oyente_tf = TransformListener(self._buffer_tf, self)

        self._cliente_mover = ActionClient(self, MoveGroup, 'move_action')
        self._cliente_ejecutar = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        self._cliente_cartesiano = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self._cliente_escena = self.create_client(ApplyPlanningScene, 'apply_planning_scene')

        # Los callbacks (joint_states, tf, respuestas de acciones) se atienden en un hilo
        # aparte para que los métodos de movimiento puedan bloquear hasta terminar.
        self._ejecutor = SingleThreadedExecutor()
        self._ejecutor.add_node(self)
        self._detener_callbacks = threading.Event()
        self._hilo_callbacks = threading.Thread(target=self._atender_callbacks, daemon=True)
        self._hilo_callbacks.start()

        self.get_logger().info('Esperando a MoveIt (move_group)...')
        self._cliente_mover.wait_for_server()
        self._cliente_ejecutar.wait_for_server()
        self._cliente_cartesiano.wait_for_service()
        self._cliente_escena.wait_for_service()
        while not all(nombre in self._posiciones_articulares for nombre in ARTICULACIONES_UR3E):
            time.sleep(PERIODO_ESPERA)

        self._anadir_suelo()
        self.get_logger().info('MoveIt listo')

    def cerrar(self) -> None:
        """Detiene el hilo de callbacks y destruye el nodo.

        Primero se para el hilo y se espera a que termine; solo entonces se cierra el
        ejecutor y se destruye el nodo, para que ningún callback en curso intente usar
        entidades ya destruidas.
        """
        self._detener_callbacks.set()
        self._hilo_callbacks.join()
        self._ejecutor.shutdown()
        self._oyente_tf.unregister()
        self.destroy_node()

    def mover_articulaciones(self, objetivo: Sequence[float]) -> bool:
        """Movimiento articular (joint): planifica con OMPL y ejecuta hasta el objetivo.

        Args:
            objetivo: Posición objetivo de cada articulación [rad].

        Returns:
            True si el movimiento se completa con éxito.
        """
        restricciones = Constraints()
        for nombre, valor in zip(ARTICULACIONES_UR3E, objetivo):
            restricciones.joint_constraints.append(JointConstraint(
                joint_name=nombre, position=float(valor),
                tolerance_above=TOLERANCIA_ARTICULAR, tolerance_below=TOLERANCIA_ARTICULAR,
                weight=1.0))

        objetivo_accion = MoveGroup.Goal()
        peticion = objetivo_accion.request
        peticion.group_name = GRUPO_PLANIFICACION
        peticion.num_planning_attempts = INTENTOS_PLANIFICACION
        peticion.allowed_planning_time = TIEMPO_MAXIMO_PLANIFICACION
        peticion.max_velocity_scaling_factor = self._factor_velocidad
        peticion.max_acceleration_scaling_factor = self._factor_velocidad
        peticion.goal_constraints.append(restricciones)
        # is_diff indica que se parte del estado actual del robot y de la escena
        peticion.start_state.is_diff = True
        objetivo_accion.planning_options.planning_scene_diff.is_diff = True
        objetivo_accion.planning_options.planning_scene_diff.robot_state.is_diff = True
        objetivo_accion.planning_options.plan_only = False

        return self._ejecutar_accion(self._cliente_mover, objetivo_accion)

    def mover_cartesiano(self, poses: List[Pose]) -> bool:
        """Mueve el efector final en línea recta pasando por la lista de poses.

        MoveIt interpola en línea recta entre poses consecutivas, por lo que con dos
        poses se obtiene un movimiento lineal y con muchas poses próximas sobre una
        circunferencia se obtiene un movimiento circular.

        Args:
            poses: Poses (en el sistema 'world') que debe recorrer el efector final.

        Returns:
            True si se puede recorrer el camino completo y la ejecución tiene éxito.
        """
        peticion = GetCartesianPath.Request()
        peticion.header.frame_id = SISTEMA_REFERENCIA
        peticion.start_state.is_diff = True
        peticion.group_name = GRUPO_PLANIFICACION
        peticion.link_name = EFECTOR_FINAL
        peticion.waypoints = [self.pose_actual()] + list(poses)
        peticion.max_step = PASO_CARTESIANO
        peticion.jump_threshold = UMBRAL_SALTO_ARTICULAR
        peticion.avoid_collisions = True
        peticion.max_velocity_scaling_factor = self._factor_velocidad
        peticion.max_acceleration_scaling_factor = self._factor_velocidad
        respuesta = self._esperar(self._cliente_cartesiano.call_async(peticion))

        if respuesta.fraction < FRACCION_COMPLETA:
            self.get_logger().error(
                f'Solo se puede recorrer el {respuesta.fraction:.0%} del camino cartesiano')
            return False

        objetivo_accion = ExecuteTrajectory.Goal()
        objetivo_accion.trajectory = respuesta.solution
        return self._ejecutar_accion(self._cliente_ejecutar, objetivo_accion)

    def pose_actual(self) -> Pose:
        """Pose actual del efector final en el sistema de referencia 'world'."""
        transformacion = self._buffer_tf.lookup_transform(
            SISTEMA_REFERENCIA, EFECTOR_FINAL, rclpy.time.Time(),
            timeout=Duration(seconds=TIEMPO_ESPERA_TF))
        pose = Pose()
        pose.position.x = transformacion.transform.translation.x
        pose.position.y = transformacion.transform.translation.y
        pose.position.z = transformacion.transform.translation.z
        pose.orientation = transformacion.transform.rotation
        return pose

    def _atender_callbacks(self) -> None:
        """Bucle del hilo de callbacks: se ejecuta hasta que se llama a cerrar()."""
        while rclpy.ok() and not self._detener_callbacks.is_set():
            self._ejecutor.spin_once(timeout_sec=PERIODO_ATENCION_CALLBACKS)

    def _al_recibir_estado(self, mensaje: JointState) -> None:
        """Guarda la última posición conocida de cada articulación."""
        for nombre, posicion in zip(mensaje.name, mensaje.position):
            self._posiciones_articulares[nombre] = posicion

    def _ejecutar_accion(self, cliente: ActionClient, objetivo: object) -> bool:
        """Envía el objetivo a una acción de MoveIt y espera a que termine."""
        manejador = self._esperar(cliente.send_goal_async(objetivo))
        if not manejador.accepted:
            self.get_logger().error('MoveIt ha rechazado el objetivo')
            return False
        resultado = self._esperar(manejador.get_result_async()).result
        if resultado.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f'MoveIt ha fallado (código {resultado.error_code.val})')
            return False
        return True

    def _anadir_suelo(self) -> None:
        """Añade el suelo como obstáculo a la escena de planificación."""
        pose_suelo = Pose()
        pose_suelo.position.z = ALTURA_CENTRO_SUELO
        pose_suelo.orientation.w = 1.0

        suelo = CollisionObject()
        suelo.id = 'suelo'
        suelo.header.frame_id = SISTEMA_REFERENCIA
        suelo.primitives.append(
            SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(DIMENSIONES_SUELO)))
        suelo.primitive_poses.append(pose_suelo)
        suelo.operation = CollisionObject.ADD

        peticion = ApplyPlanningScene.Request()
        peticion.scene = PlanningScene(is_diff=True, robot_state=RobotState(is_diff=True))
        peticion.scene.world.collision_objects.append(suelo)
        self._esperar(self._cliente_escena.call_async(peticion))

    @staticmethod
    def _esperar(futuro: Future) -> Optional[object]:
        """Bloquea hasta que el futuro se complete (lo atiende el hilo de callbacks)."""
        while not futuro.done():
            time.sleep(PERIODO_ESPERA)
        return futuro.result()
