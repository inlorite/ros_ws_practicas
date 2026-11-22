"""Instalación del paquete practica2 (nodos, launch y configuración)."""

from glob import glob

from setuptools import find_packages, setup

package_name = 'practica2'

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
    description='Práctica 2: ingesta, calibración y procesamiento de imágenes',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'capturador_imagenes = practica2.capturador_imagenes:main',
            'rectificador_imagenes = practica2.rectificador_imagenes:main',
        ],
    },
)
