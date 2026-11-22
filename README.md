# Prácticas de Robótica y Automatización Inteligente (ROS 2 Jazzy)

Espacio de trabajo de ROS 2 con las prácticas de la asignatura.

```
src/
├── launcher_robots_lab_robotica/   # Proporcionado: lanzadores y configuración de los UR3e
├── rg2_driver/                     # Proporcionado: driver de la pinza RG2
├── practica_1/                     # Práctica 1: datos cinemáticos del UR3e
│   ├── practica1_interfaces/       #   mensaje personalizado EstadoCinematico
│   └── practica1/                  #   nodos, launch y configuración
└── practica_2/                     # Práctica 2: cámara, calibración y OpenCV
    └── practica2/                  #   nodos, launch y configuración
resultados/                         # Datos generados al ejecutar las prácticas
```

- [Práctica 1: extracción y análisis de datos cinemáticos](src/practica_1/README.md)
- [Práctica 2: ingesta, calibración y procesamiento de imágenes](src/practica_2/README.md)

## Compilación

Dentro del contenedor:

```bash
cd ~/ros_workspace
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```
