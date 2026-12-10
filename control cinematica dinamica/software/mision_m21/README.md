# AETHER · Adquisición y visualización frontal LiDAR del JS6300

M21 reproduce las poses de las cuatro corridas M20 con 2 kg. La cámara RGB,
la ruta seleccionada, la indicación gamma y la orden aplicada proceden del
lazo M20 de Gazebo Harmonic, ROS 2 Jazzy y Simulink R2025b. La adquisición
complementaria de Gazebo conserva las cajas y el montaje frontal, con un
sensor virtual de 151 × 19, 5 Hz, acimut de −75° a +75°, elevación de −35°
a +40° y rango de 0,07 a 8 m. La navegación M20 empleó el LiDAR planar.

| Panel | Datos y presentación |
| --- | --- |
| Perspectiva 3D | Geometría y mallas del SDF. Los muros del corte gráfico se muestran a 0,67 m. La capa sobre el piso representa el campo OpenMC a 0,80 m con escala logarítmica de tasa. |
| Cámara | Captura RGB original de Gazebo, asociada por el sello de la cámara frontal. |
| LiDAR 3D | Superficie en perspectiva de conducción. El recuadro contiene la imagen frontal de rango en perspectiva de 106° a partir de los retornos XYZ de `PointCloud2`. Usa la paleta de la figura 3.31, sin dibujar los puntos como marcas. El color representa la distancia radial al sensor y el gris indica falta de retorno. |

El abanico azul ilustra once consignas diagnósticas a 0,43 m/s entre
−0,63 y +0,63 rad/s con horizonte de 2,7 s. El modelo de velocidad
constante integra el centro de la base en el plano XY. Las proyecciones
azules pueden intersectar obstáculos y sirven para interpretar el giro.
La flecha naranja representa la orden que aplicó Simulink, proyectada
con el mismo horizonte. Un arco naranja alrededor de la base indica
giro sin traslación y un círculo indica detención. La ruta elegida por
ROS 2 aparece en naranja discontinuo y el recorrido medido en gris oscuro.

## Preparación y adquisición

Ejecutar desde la raíz del proyecto. El lanzador de percepción reutiliza
el entorno local Jazzy–Harmonic y la configuración de los estudios M15
y M20. Cada caso se ejecuta tras generar sus poses y SDF.

```bash
base='control cinematica dinamica'
src="$base/software/mision_m21"
m20="$base/estudios/js6300_m20"
m21="$base/estudios/js6300_m21"
for caso in obstaculo_simple obstaculos_alternos bloqueo_total obstaculo_presupuesto_bajo; do
    pasos=$(/usr/bin/python3 "$src/preparar_nube.py" "$m20/$caso" "$m21/$caso")
    ROS_DOMAIN_ID=135 AETHER_GZ_PARTITION="aether_m21_$caso" \
        bash "$base/software/percepcion_m15/adquirir.sh" "$PWD" "$m21/$caso" "$pasos"
    /usr/bin/python3 "$src/verificar_nube.py" "$m21/$caso"
done
```

El puente publica en `/aether/m15/scan/points`, nombre que conserva el
registrador original. La cabecera binaria usa little endian, con el sello
en ns (`int64`), ancho y alto (`uint32`) seguidos de ternas XYZ
`float32` en metros. El marco `lidar_link` usa +x hacia delante, +y
a la izquierda y +z hacia arriba. El verificador coteja las cajas, la pose
de reproducción, la continuidad temporal y ambas dimensiones de la nube.

## Video y vista interactiva

La generación usa el Python del sistema con NumPy, SciPy, Matplotlib,
Pillow y los módulos VTK ya disponibles. VTK decima las mallas STL.
La rasterización de los paneles usa Pillow y FFmpeg codifica el H.264.
En el video, cada cuadro de estudio abarca 0,20 s de pantalla. Las
capturas se tomaron aproximadamente cada 0,60 s virtuales. El archivo
`sellos_video.csv` permite cotejar cámara, nube y control cuadro a cuadro.
`verificacion_video.json` conserva la comprobación por caso.

```bash
MPLCONFIGDIR=/tmp/aether_m21_matplotlib \
    /usr/bin/python3 "$src/reproduccion.py" "$m20" "$m21"
```

Para inspeccionar el LiDAR, iniciar en terminales ROS 2 Jazzy con el
mismo dominio DDS. El perfil abre la superficie 3D. Se pueden habilitar
la imagen frontal de rango y la nube XYZ original. Se conserva el sello de cada
nube y se usa el perfil QoS de sensores.

| Tópico bajo `/aether/m21/reproduccion` | Tipo y contenido |
| --- | --- |
| `points` | `PointCloud2` 151 × 19 en `lidar_link`. |
| `rango` | `Image` 32FC1, rango radial en metros, con NaN para retorno inválido. |
| `imagen_profundidad` | `Image` rgb8 con la misma escala 0 a 8 m del video. |
| `entorno_3d` | `Image` rgb8 de la superficie observada desde una vista elevada. |
| `camera_info` | `CameraInfo` en el marco óptico de la proyección de 562 × 282 píxeles. |

Cada píxel usa sus ángulos de acimut y elevación para localizar el
retorno más cercano en la rejilla original. Se ponderan los vecinos
compatibles dentro de un umbral de `max(0.16 m, 0.14 × rango)` para
preservar los saltos de profundidad. La imagen expresa rango radial
desde el sensor. Para obtener una coordenada sobre el eje óptico hay
que multiplicar ese rango por la componente axial de la dirección
del píxel normalizada.

La vista de conducción toma dos triángulos por celda angular. Cada cara
requiere sus tres retornos válidos y un salto máximo compatible con el
umbral de rango. El dibujo de las caras usa una cámara elevada en el
marco de la base. La huella y la retícula son referencias gráficas. La
ruta del video procede del registro M20.

```bash
rviz2 -d "$src/lidar_frontal.rviz"
# En la segunda terminal, desde el mismo directorio del proyecto:
python3 "$src/reproducir_ros.py" "$m21/obstaculos_alternos"
```

## Cajas de detección y comparación de rutas

`obstaculos.py` reproduce los barridos de 91 rangos con la pose
interpolada al sello de cada barrido planar. El contador de celdas
confirmadas debe coincidir con el registro M20. Se agrupan las celdas
de 60 mm y se les asocian retornos 3D de una ventana causal de 1,8 s.
El mapa estático y el filtro de altura entre 0,035 y 1,00 m descartan
las superficies permanentes y el piso. Se exigen tres celdas confirmadas,
doce retornos y un desnivel observado de 0,12 m.

La envolvente acumula los límites observados a partir de los percentiles
2 y 98 por eje. Las caras ocultas quedan sin medir. Si una dimensión
resulta inferior a 0,10 m se amplía solo para dibujarla y se conserva
la dimensión medida en el registro. El cotejo compara con el SDF tras
estimar las cajas. Los obstáculos estáticos detectados se conservan
en la vista aunque dejen de recibir retornos.

El video dibuja la ruta anterior en gris discontinuo y la seleccionada
en naranja. Los sellos indicados en la tarjeta se extraen de las
consignas de ROS 2, por separado del sello de la nube. En el caso
alternado, las dos cajas se confirman en el ciclo de 0,8 s. La ruta
seleccionada pasa al este de O1 y al oeste de O2.

La regeneración del video escribe `cajas_3d.json` por caso, con las
envolventes observadas y gráficas por sello. `detecciones_cajas.json`
reúne los cotejos y las rutas anterior y elegida de cada evento.
El publicador carga el archivo por caso para superponer las cajas
en el tópico `entorno_3d`. El tópico de profundidad frontal conserva
los rangos originales reproyectados.
