# AETHER · JS6300 M13

La misión transporta 2 kg en la pinza con el brazo en estiba. Cada
0,20 s el complemento de Gazebo publica odometría, LiDAR y cámara
nativos en ROS 2. Simulink usa posiciones de paso, realimentación en
pose, protección LiDAR y alineación visual. El complemento aplica la
consigna de velocidad que lleva el sello de ese intercambio. El reloj
avanza dos pasos de 0,10 s por decisión. Ausencia de acuse implica
detención. La masa equivalente de 39,9497 kg y el tensor compuesto
incluyen el lastre. Se usa odometría de la planta en coordenadas del
mundo. La referencia bicolor es un accesorio virtual de inspección.
El modelo equivale a locomoción plana y brazo unido rígidamente a la
base durante la misión.

El JS6300 conserva la planta, corte A–A y distribución de contenedores
del caso M12. El campo fotónico y de aire proceden de ese cálculo.
La capa de OpenMC se proyecta en planta para el video. La dosis
en la cámara se integra después sobre la trayectoria ejecutada.
Los equipos comerciales exactos quedan pendientes de cualificación.

## Ejecución

Correr desde la raíz del proyecto. Se reutilizan MATLAB R2025b con
ROS Toolbox y Simulink, las capas instaladas de ROS 2 Jazzy y
Gazebo Harmonic 8.15, Python con NumPy y SciPy, Poppler y FFmpeg.
El lanzador usa el volumen de estudio y un montaje privado. Gazebo
y MATLAB comparten loopback y el transporte local de DDS. El dominio
es configurable y los nombres de Gazebo se aíslan por dominio.

```bash
base='control cinematica dinamica'
fuente="$base/software/mision_m13"
m12="$base/estudios/js6300_m12"
out="$base/estudios/js6300_m13"

mkdir -p "$out"
python=/usr/bin/python3
"$python" "$fuente/preparar.py" "$m12" "$out"
ROS_DOMAIN_ID=87 "$fuente/ejecutar.sh" "$out" 225

"$python" "$fuente/preparar.py" "$m12" "$out/prueba_lidar" --variante obstaculo
ROS_DOMAIN_ID=88 "$fuente/ejecutar.sh" "$out/prueba_lidar" 12

"$python" "$fuente/preparar.py" "$m12" "$out/prueba_rgb" --variante sin_tarjeta
ROS_DOMAIN_ID=88 "$fuente/ejecutar.sh" "$out/prueba_rgb" 12

mkdir -p docs/build
"$python" "$fuente/validar.py" "$out" "$m12" docs/build/js6300_m13_resultados.tex
"$python" "$fuente/video.py" "$out" "$m12/campo_visual.npz"
```

El obstáculo se interpone en el primer tramo. Para ensayar pérdida de
referencia visual, se inicia frente al bastidor y se retira la tarjeta
del mundo de prueba. El LiDAR permanece activo. El horizonte es un
límite de ejecución. La condición de término viene del controlador.

## Archivos

| Salida | Uso |
|---|---|
| `parametros.json` | Puntos de paso, paso de integración, carga, centro de masa y calibración de cámara. |
| `aether_js6300_m13.urdf`, `js6300_m13.sdf` | Robot con calibración virtual y mundo de Gazebo con sensores activos. |
| `aether_js6300_lazo_cerrado.slx` | Diagrama Simulink. Carga los archivos de `matlab/js6300` desde la raíz del proyecto. |
| `lazo_gazebo.csv`, `consignas_simulink.csv`, `barridos.csv` | Pose medida de la planta, acuses, diagnóstico y rangos. |
| `capturas/indice.csv` | Tiempos de las vistas cenital, 3D y frontal que publica Gazebo. |
| `modelo_simulink.png`, `senales_lazo_cerrado.pdf` | Exportación nativa de Simulink y gráficas de MATLAB. |
| `mision_js6300_lazo_cerrado.mp4` | Video a 25 cuadros/s con las cuatro vistas sincronizadas a avance aproximado ×3. |

## Despiece CAD y compilación de la tesis

La fuente FreeCAD es `mechanical system/estudios/fase9_e04/AETHER-R07-E04.FCStd`.
Las láminas muestran los desplazamientos gráficos de cada grupo, con ejes
discontinuos y globos de referencia. Las posiciones unitarias se
consultan en la lista procedente del CAD e incluida en M12.

```bash
cad='mechanical system/cad/ensamble_m13'
mkdir -p "$out/cad"
"$python" "$cad/preparar_mallas.py" "$m12/cad/geometria_ensamble_e04.npz" "$out/cad/mallas_e04.npz"
for caso in ensamble_integrado explosion_general explosion_traccion explosion_manipulador explosion_gabinete explosion_enfriamiento; do
  blender -b -t 5 --factory-startup -P "$cad/render_cad.py" -- "$out/cad" --caso "$caso"
done
"$python" "$cad/rotular.py" "$out/cad" "$m12/cad/inventario_ensamble_e04.csv"
./scripts/build_docs.sh
```
