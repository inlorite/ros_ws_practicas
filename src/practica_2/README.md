# Práctica 2: ingesta, calibración y procesamiento de imágenes

Paquete `practica2` (ament_python). Cada requisito tiene su propio launch:

| Requisito | Launch | Qué hace |
|---|---|---|
| 1. Publicador de imágenes | `camara.launch.py` | `usb_cam` publica la cámara en `/usb_cam/image_raw` y `rqt_image_view` la muestra |
| 2. Ingesta de imágenes | `captura.launch.py` | El nodo `capturador_imagenes` guarda 10 imágenes diferentes entre sí |
| 3. Calibración | `calibracion.launch.py` | Lanza `cameracalibrator` del paquete `camera_calibration` |
| 4. Aplicar la calibración | `rectificacion.launch.py` | El nodo `rectificador_imagenes` corrige la distorsión con OpenCV y publica `/usb_cam/image_rect` |

Los dos nodos convierten el mensaje `sensor_msgs/Image` a imagen de OpenCV con
`cv_bridge`.

## Preparación

El paquete `camera_calibration` no viene instalado en la imagen Docker. Está declarado
como dependencia en `package.xml`, así que se instala con `rosdep`:

```bash
cd ~/ros_workspace
sudo apt update
rosdep install --from-paths src --ignore-src -r -y    # o: sudo apt install ros-jazzy-camera-calibration
colcon build --symlink-install --packages-select practica2
source install/setup.bash
```

> Lo instalado con `apt` se pierde si se elimina el contenedor (`docker compose down`);
> en ese caso hay que repetir el `rosdep install`.

La cámara tiene que ser visible dentro del contenedor (por ejemplo `/dev/video0`). En los
PCs del laboratorio los perfiles `--lab`/`--lab-gpu` montan `/dev`. Para saber qué
dispositivo es: `v4l2-ctl --list-devices` o `ls /dev/video*` (muchas cámaras USB crean
dos dispositivos seguidos; la imagen sale por el primero).

## Ejecución paso a paso

Cada paso en una terminal distinta (con `source ~/ros_workspace/install/setup.bash`).

**1. Cámara** (dejar en marcha durante los demás pasos):

```bash
ros2 launch practica2 camara.launch.py dispositivo:=/dev/video0
```

**2. Captura de 10 imágenes.** Mover la cámara o lo que tiene delante entre capturas:
solo se guarda una imagen si es claramente distinta de todas las anteriores.

```bash
ros2 launch practica2 captura.launch.py
```

Las imágenes quedan en `~/ros_workspace/resultados/practica2/imagenes/<fecha_hora>/`.

**3. Calibración.** Hace falta un tablero de ajedrez impreso. `tablero` son las esquinas
**interiores** (un tablero de 9x7 casillas tiene 8x6) y `cuadro`, el lado de una casilla
en metros (medirlo con regla):

```bash
ros2 launch practica2 calibracion.launch.py tablero:=8x6 cuadro:=0.025
```

Mover el tablero por toda la imagen, inclinándolo y acercándolo/alejándolo, hasta que
las barras X, Y, Size y Skew se pongan verdes. Con una lente de ojo de pez (gran angular
de más de ~120°) hay que poner antes la barra *Camera type* del calibrador en
**1 : fisheye**; el rectificador admite los dos modelos. Pulsar **CALIBRATE** (tarda un poco) y
después **SAVE**. Los resultados se guardan en `/tmp/calibrationdata.tar.gz`; copiar el
fichero de calibración al paquete y recompilar:

```bash
mkdir -p /tmp/calibracion && tar -xzf /tmp/calibrationdata.tar.gz -C /tmp/calibracion
cp /tmp/calibracion/ost.yaml ~/ros_workspace/src/practica_2/practica2/config/calibracion_camara.yaml
cd ~/ros_workspace && colcon build --symlink-install --packages-select practica2
```

(Opcionalmente, **COMMIT** guarda también la calibración en la propia cámara, en
`~/.ros/camera_info/usb_cam.yaml`, y `usb_cam` la publica en `/usb_cam/camera_info`).

**4. Rectificación:**

```bash
ros2 launch practica2 rectificacion.launch.py
# o con otro fichero:
ros2 launch practica2 rectificacion.launch.py archivo_calibracion:=/tmp/calibracion/ost.yaml
```

Se abre una ventana con la imagen original (izquierda) y la rectificada (derecha), y la
imagen corregida se publica en `/usb_cam/image_rect` (se puede ver también con
`rqt_image_view`).

## Decisiones de diseño

- **Topic de la cámara.** En esta versión de `usb_cam` (0.8) la imagen se publica en
  `image_raw` relativo al espacio de nombres, así que la cámara se lanza en el espacio
  de nombres `usb_cam` para obtener `/usb_cam/image_raw` (el topic que usa el ejemplo de
  la asignatura).
- **Formato de píxel `mjpeg2rgb`.** La cámara envía MJPEG, que está disponible en todas
  sus resoluciones, y `usb_cam` lo decodifica a RGB, un formato que entienden sin
  problemas `cv_bridge`, `camera_calibration` y `rqt_image_view`. Se configura en
  `practica2/config/camara.yaml`.
- **Enfoque fijo.** El autoenfoque se desactiva (`autofocus: false`): si el enfoque
  cambia, cambia la focal y la calibración deja de ser válida.
- **Imágenes diferentes.** Cada imagen se reduce a 80x60 en escala de grises y se compara
  con **todas** las ya guardadas (no solo con la última) mediante la diferencia media de
  intensidad. Reducirla hace que el ruido del sensor apenas influya. Además hay un
  intervalo mínimo de 0,5 s entre capturas. El umbral y el intervalo se configuran en
  `practica2/config/parametros.yaml`.
- **Rectificación eficiente.** Las tablas de corrección (`cv2.initUndistortRectifyMap`) se
  calculan una sola vez y se aplican a cada imagen con `cv2.remap`, mucho más rápido que
  `cv2.undistort` en cada fotograma. El parámetro `alpha` decide si se recortan los
  bordes negros que aparecen al corregir (0) o se conservan todos los píxeles (1).
- **Calibración en formato estándar.** Se lee directamente el `ost.yaml` que genera
  `camera_calibration` (formato `CameraInfo` de ROS), sin convertirlo. Se admiten los
  modelos `plumb_bob` y `rational_polynomial` (lentes normales, corregidos con
  `cv2.initUndistortRectifyMap`) y `equidistant` (ojo de pez, corregido con
  `cv2.fisheye`).
