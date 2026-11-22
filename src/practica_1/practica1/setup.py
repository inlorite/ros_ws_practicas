"""Instalación del paquete practica1 (nodos, launch y configuración)."""

from glob import glob

from setuptools import find_packages, setup

package_name = 'practica1'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Iñigo Lorite',
    maintainer_email='inigo.lorite.lobato@opendeusto.es',
    description='Práctica 1: extracción y análisis de datos cinemáticos del UR3e',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'calculador_cinematico = practica1.calculador_cinematico:main',
            'registrador_datos = practica1.registrador_datos:main',
            'ejecutor_trayectorias = practica1.ejecutor_trayectorias:main',
            'graficar_trayectorias = practica1.graficador:main',
        ],
    },
)
