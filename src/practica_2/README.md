# Práctica 2: ingesta, calibración y procesamiento de imágenes

Paquete `practica2` que publica la imagen de una cámara USB con `usb_cam`, guarda una serie
de imágenes diferentes, calibra la cámara con `camera_calibration` y corrige la distorsión
de la lente con OpenCV. Cada requisito tiene su propio launch.

## Requisitos

| Requisito | Launch | Solución |
|---|---|---|
| 1. Publicador de imágenes | `camara.launch.py` | `usb_cam` publica `/usb_cam/image_raw` y `rqt_image_view` la muestra |
| 2. Ingesta de 10 imágenes diferentes | `captura.launch.py` | Nodo `capturador_imagenes` |
| 3. Calibración con `camera_calibration` | `calibracion.launch.py` | `cameracalibrator` con un tablero de ajedrez |
| 4. Aplicar la calibración con OpenCV | `rectificacion.launch.py` | Nodo `rectificador_imagenes`, que publica `/usb_cam/image_rect` |

Los dos nodos propios convierten `sensor_msgs/Image` a OpenCV con `cv_bridge`.

## Funcionamiento

```mermaid
flowchart LR
    cam["<b>usb_cam</b><br/>① publicador"]
    visor["rqt_image_view"]
    cap["<b>capturador_imagenes</b><br/>② ingesta"]
    pngs[("10 imágenes<br/>PNG")]
    calib["<b>cameracalibrator</b><br/>③ calibración"]
    yaml[("calibracion_<br/>camara.yaml")]
    rect["<b>rectificador_imagenes</b><br/>④ OpenCV"]
    salida["/usb_cam/image_rect<br/>+ ventana comparativa"]

    cam -->|"/usb_cam/image_raw"| visor
    cam --> cap --> pngs
    cam --> calib --> yaml
    cam --> rect
    yaml -.->|"parámetros"| rect
    rect --> salida

    classDef nodo fill:#dbeafe,stroke:#2563eb,color:#1e3a8a
    classDef externo fill:#f3f4f6,stroke:#6b7280,color:#111827
    classDef datos fill:#dcfce7,stroke:#16a34a,color:#14532d
    class cap,rect nodo
    class cam,visor,calib,salida externo
    class pngs,yaml datos
```

En azul, los nodos propios; en gris, los de ROS; en verde, los ficheros generados.

## Estructura

Rutas relativas a `practica2/`:

| Fichero | Contenido |
|---|---|
| `practica2/capturador_imagenes.py` | Nodo suscriptor que guarda 10 imágenes distintas entre sí y termina |
| `practica2/comparacion_imagenes.py` | Cálculo de la diferencia entre dos imágenes |
| `practica2/rectificador_imagenes.py` | Nodo que corrige la distorsión, publica la imagen y la muestra junto a la original |
| `practica2/calibracion.py` | Lectura del YAML de calibración y cálculo de la rectificación con OpenCV |
| `practica2/topicos.py` | Nombres de los topics |
| `config/camara.yaml` | Parámetros de `usb_cam` (640x480, 30 fps, MJPEG, enfoque fijo) |
| `config/parametros.yaml` | Parámetros de los dos nodos (número de imágenes, umbral, `alpha`...) |
| `launch/*.launch.py` | Un launch por requisito (ver tabla de requisitos) |

## Ejecución

`camera_calibration` no viene en la imagen Docker; se instala con `rosdep` (está declarado
en `package.xml`):

```bash
cd ~/ros_workspace
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select practica2
source install/setup.bash
```

Cada paso en una terminal (con el `source` anterior). La cámara (paso 1) se deja en marcha.

```bash
# 1. Cámara (ver dispositivos con: v4l2-ctl --list-devices)
ros2 launch practica2 camara.launch.py dispositivo:=/dev/video0

# 2. Captura: mover la cámara o la escena; se guarda en resultados/practica2/imagenes/<fecha_hora>/
ros2 launch practica2 captura.launch.py

# 3. Calibración: tablero = esquinas interiores (9x7 casillas -> 8x6), cuadro = lado en metros
ros2 launch practica2 calibracion.launch.py tablero:=8x6 cuadro:=0.025

# 4. Rectificación
ros2 launch practica2 rectificacion.launch.py
```

**Calibración (paso 3).** Mover el tablero por toda la imagen, inclinándolo y a distintas
distancias, hasta que se active **CALIBRATE**; pulsarlo y después **SAVE**. Con lente de
ojo de pez, poner antes *Camera type* en **fisheye**. Para que el paso 4 use el resultado:

```bash
mkdir -p /tmp/calibracion && tar -xzf /tmp/calibrationdata.tar.gz -C /tmp/calibracion
cp /tmp/calibracion/ost.yaml ~/ros_workspace/src/practica_2/practica2/config/calibracion_camara.yaml
colcon build --symlink-install --packages-select practica2
```

También se puede indicar otro fichero: `rectificacion.launch.py archivo_calibracion:=<ruta>`.

## Decisiones de diseño

- **Imágenes diferentes.** Cada imagen se reduce a 80x60 en gris (así el ruido del sensor
  apenas influye) y solo se guarda si su diferencia media con **todas** las ya guardadas
  supera un umbral, con al menos 0,5 s entre capturas.
- **Rectificación eficiente.** Las tablas de corrección se calculan una vez
  (`cv2.initUndistortRectifyMap`) y se aplican a cada imagen con `cv2.remap`. `alpha`
  decide si se recortan los bordes negros (0) o se conserva toda la imagen (1).
- **Calibración estándar.** Se lee directamente el `ost.yaml` de `camera_calibration`. Se
  admiten lentes normales (`plumb_bob`, `rational_polynomial`) y ojo de pez
  (`equidistant`, con `cv2.fisheye`).
- **Cámara.** `usb_cam` se lanza en el espacio de nombres `usb_cam` para publicar en
  `/usb_cam/image_raw`. Se usa MJPEG (disponible en todas las resoluciones) y el
  autoenfoque desactivado, porque si el enfoque cambia la calibración deja de ser válida.
