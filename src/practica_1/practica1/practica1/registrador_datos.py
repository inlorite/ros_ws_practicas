"""Nodo que almacena en disco el estado cinemático de cada trayectoria.

Se suscribe al mensaje personalizado EstadoCinematico y escribe un fichero CSV
distinto por cada trayectoria (campo `trayectoria` del mensaje), de modo que los
datos de posición, velocidad y aceleración de cada una quedan separados.
"""

import csv
from datetime import datetime
from pathlib import Path
from typing import List, Optional, TextIO

from practica1.comun import NODO_REGISTRADOR, PROFUNDIDAD_COLA_DATOS
from practica1.comun import TOPICO_ESTADO_CINEMATICO
from practica1_interfaces.msg import EstadoCinematico
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time

DIRECTORIO_SALIDA_POR_DEFECTO = '~/ros_workspace/resultados/practica1'
FORMATO_NOMBRE_SESION = '%Y-%m-%d_%H-%M-%S'
NANOSEGUNDOS_POR_SEGUNDO = 1e9
# Cada cuánto se vuelcan a disco los datos en memoria intermedia [s]
PERIODO_VOLCADO = 1.0
MAGNITUDES = ('posicion', 'velocidad', 'aceleracion')


class FicheroTrayectoria:
    """CSV con las muestras de una única trayectoria."""

    def __init__(self, ruta: Path, nombres_articulaciones: List[str]) -> None:
        """Abre el fichero y escribe la cabecera.

        Args:
            ruta: Ruta del CSV a crear.
            nombres_articulaciones: Articulaciones, en el orden de los mensajes.
        """
        self.ruta = ruta
        self.numero_muestras = 0
        self._tiempo_inicial: Optional[float] = None
        self._tiempo_final: Optional[float] = None
        self._fichero: TextIO = ruta.open('w', newline='')
        self._escritor = csv.writer(self._fichero)
        self._escritor.writerow(self._cabecera(nombres_articulaciones))

    @property
    def duracion(self) -> float:
        """Tiempo transcurrido entre la primera y la última muestra [s]."""
        if self._tiempo_inicial is None or self._tiempo_final is None:
            return 0.0
        return self._tiempo_final - self._tiempo_inicial

    def escribir(self, tiempo: float, mensaje: EstadoCinematico) -> None:
        """Añade una fila con la muestra recibida.

        Se guarda tanto la marca de tiempo absoluta como el tiempo relativo al inicio
        de la trayectoria, que es el que interesa para representar su evolución.
        """
        if self._tiempo_inicial is None:
            self._tiempo_inicial = tiempo
        self._tiempo_final = tiempo
        fila = [f'{tiempo:.6f}', f'{tiempo - self._tiempo_inicial:.6f}']
        fila += list(mensaje.posicion) + list(mensaje.velocidad) + list(mensaje.aceleracion)
        self._escritor.writerow(fila)
        self.numero_muestras += 1

    def volcar(self) -> None:
        """Fuerza la escritura en disco de lo que haya en memoria intermedia."""
        self._fichero.flush()

    def cerrar(self) -> None:
        """Cierra el fichero."""
        self._fichero.close()

    @staticmethod
    def _cabecera(nombres_articulaciones: List[str]) -> List[str]:
        """Nombres de columna: tiempos y, por cada magnitud, una columna por articulación."""
        cabecera = ['tiempo_absoluto_s', 'tiempo_relativo_s']
        for magnitud in MAGNITUDES:
            cabecera += [f'{magnitud}_{nombre}' for nombre in nombres_articulaciones]
        return cabecera


class RegistradorDatos(Node):
    """Guarda en un CSV por trayectoria los mensajes EstadoCinematico recibidos."""

    def __init__(self) -> None:
        """Crea el directorio de la sesión y el suscriptor."""
        super().__init__(NODO_REGISTRADOR)

        directorio_base = Path(self.declare_parameter(
            'directorio_salida', DIRECTORIO_SALIDA_POR_DEFECTO).value).expanduser()
        # Cada ejecución se guarda en su propia carpeta para no sobrescribir datos previos
        self._directorio_sesion = directorio_base / datetime.now().strftime(FORMATO_NOMBRE_SESION)
        self._directorio_sesion.mkdir(parents=True, exist_ok=True)

        self._fichero_actual: Optional[FicheroTrayectoria] = None
        self._trayectoria_actual = ''

        self.create_subscription(
            EstadoCinematico, TOPICO_ESTADO_CINEMATICO, self._al_recibir_estado,
            PROFUNDIDAD_COLA_DATOS)
        self.create_timer(PERIODO_VOLCADO, self._volcar)

        self.get_logger().info(f'Guardando los datos en {self._directorio_sesion}')

    def _al_recibir_estado(self, mensaje: EstadoCinematico) -> None:
        """Escribe la muestra en el CSV de su trayectoria."""
        if self._fichero_actual is None or mensaje.trayectoria != self._trayectoria_actual:
            self._empezar_trayectoria(mensaje)
        tiempo = Time.from_msg(mensaje.header.stamp).nanoseconds / NANOSEGUNDOS_POR_SEGUNDO
        self._fichero_actual.escribir(tiempo, mensaje)

    def _empezar_trayectoria(self, mensaje: EstadoCinematico) -> None:
        """Cierra el CSV de la trayectoria anterior y abre uno nuevo."""
        self.cerrar_fichero_actual()
        self._trayectoria_actual = mensaje.trayectoria
        ruta = self._ruta_libre(mensaje.trayectoria)
        self._fichero_actual = FicheroTrayectoria(ruta, list(mensaje.nombres))
        self.get_logger().info(f'Registrando "{mensaje.trayectoria}" en {ruta.name}')

    def _ruta_libre(self, trayectoria: str) -> Path:
        """Ruta del CSV de la trayectoria sin sobrescribir uno existente.

        Si una trayectoria con el mismo nombre se repite en la sesión, se añade un
        sufijo numérico para conservar ambas ejecuciones por separado.
        """
        ruta = self._directorio_sesion / f'{trayectoria}.csv'
        repeticion = 1
        while ruta.exists():
            repeticion += 1
            ruta = self._directorio_sesion / f'{trayectoria}_{repeticion}.csv'
        return ruta

    def _volcar(self) -> None:
        """Vuelca periódicamente a disco para no perder datos si el proceso muere."""
        if self._fichero_actual is not None:
            self._fichero_actual.volcar()

    def cerrar_fichero_actual(self) -> None:
        """Cierra el CSV abierto (si lo hay) e informa de lo registrado."""
        if self._fichero_actual is None:
            return
        self._fichero_actual.cerrar()
        self.get_logger().info(
            f'"{self._trayectoria_actual}": {self._fichero_actual.numero_muestras} muestras, '
            f'{self._fichero_actual.duracion:.2f} s -> {self._fichero_actual.ruta}')
        self._fichero_actual = None


def main(args: Optional[List[str]] = None) -> None:
    """Punto de entrada del nodo."""
    # Sin el manejador de señales de rclpy, Ctrl+C llega como KeyboardInterrupt sin
    # cerrar antes el contexto de ROS, así el resumen final todavía puede publicarse.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    nodo = RegistradorDatos()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Imprescindible para que el último CSV quede completo en disco
        nodo.cerrar_fichero_actual()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
