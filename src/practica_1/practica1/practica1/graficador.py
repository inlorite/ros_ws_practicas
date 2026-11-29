"""Genera las gráficas de posición, velocidad y aceleración de cada trayectoria.

Lee los CSV que escribe el registrador y, por cada uno, guarda junto a él un PNG con
tres gráficas (una por magnitud) frente al tiempo relativo de la trayectoria.

Uso:
    ros2 run practica1 graficar_trayectorias <carpeta_de_la_sesion>
"""

import argparse
import csv
from itertools import cycle
from pathlib import Path
from typing import Dict, List, Optional

import matplotlib
import matplotlib.pyplot as plt

COLUMNA_TIEMPO = 'tiempo_relativo_s'
MAGNITUDES = {
    'posicion': 'Posición [rad]',
    'velocidad': 'Velocidad [rad/s]',
    'aceleracion': 'Aceleración [rad/s²]',
}
TAMANO_FIGURA = (10, 9)  # [pulgadas]
RESOLUCION = 120  # [ppp]
# Estilos de línea alternos: algunas articulaciones se mueven exactamente igual (p. ej.
# wrist_3 compensa el giro de la base para mantener la orientación de la herramienta) y,
# con línea continua, una curva taparía por completo a la otra.
ESTILOS_LINEA = ('-', '--')


class GraficadorTrayectoria:
    """Representa la evolución temporal de una trayectoria guardada en CSV."""

    def __init__(self, ruta_csv: Path) -> None:
        """Carga el CSV en memoria como un diccionario columna -> valores."""
        self._ruta_csv = ruta_csv
        self._columnas = self._leer_columnas(ruta_csv)

    def guardar(self) -> Path:
        """Dibuja las tres magnitudes y guarda la figura como PNG junto al CSV.

        Returns:
            Ruta del PNG generado.
        """
        figura, ejes = plt.subplots(len(MAGNITUDES), 1, sharex=True, figsize=TAMANO_FIGURA)
        tiempo = self._columnas[COLUMNA_TIEMPO]
        for eje, (magnitud, etiqueta) in zip(ejes, MAGNITUDES.items()):
            prefijo = f'{magnitud}_'
            columnas = [nombre for nombre in self._columnas if nombre.startswith(prefijo)]
            for columna, estilo in zip(columnas, cycle(ESTILOS_LINEA)):
                eje.plot(tiempo, self._columnas[columna], linestyle=estilo,
                         label=columna[len(prefijo):])
            eje.set_ylabel(etiqueta)
            eje.grid(True)
        ejes[0].legend(loc='upper right', fontsize='small')
        ejes[-1].set_xlabel('Tiempo [s]')
        figura.suptitle(self._ruta_csv.stem)
        figura.tight_layout()

        ruta_png = self._ruta_csv.with_suffix('.png')
        figura.savefig(ruta_png, dpi=RESOLUCION)
        plt.close(figura)
        return ruta_png

    @staticmethod
    def _leer_columnas(ruta_csv: Path) -> Dict[str, List[float]]:
        """Lee un CSV numérico con cabecera y lo devuelve organizado por columnas."""
        with ruta_csv.open(newline='') as fichero:
            lector = csv.DictReader(fichero)
            columnas: Dict[str, List[float]] = {nombre: [] for nombre in lector.fieldnames}
            for fila in lector:
                for nombre, valor in fila.items():
                    columnas[nombre].append(float(valor))
        return columnas


def main(args: Optional[List[str]] = None) -> None:
    """Genera un PNG por cada CSV de la carpeta indicada."""
    analizador = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    analizador.add_argument('carpeta', type=Path,
                            help='Carpeta de una sesión del registrador (contiene los CSV)')
    argumentos = analizador.parse_args(args)
    # Backend sin ventanas: solo se escriben ficheros (funciona también sin pantalla)
    matplotlib.use('Agg')

    rutas_csv = sorted(argumentos.carpeta.expanduser().glob('*.csv'))
    if not rutas_csv:
        print(f'No hay ficheros CSV en {argumentos.carpeta}')
        return
    for ruta_csv in rutas_csv:
        print(f'Gráfica generada: {GraficadorTrayectoria(ruta_csv).guardar()}')


if __name__ == '__main__':
    main()
