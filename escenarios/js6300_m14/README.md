# AETHER · JS6300 M14

El conjunto de 39,9497 kg conserva el brazo en estiba y el lastre de 2 kg.
El complemento aplica gravedad en Gazebo y calcula las reacciones en
seis puntos por oruga. Las cotas del piso proceden de las losas SDF.
La rigidez de 15 kN/m y el amortiguamiento de 220 N·s/m son valores por
punto del banco. Se regulariza el deslizamiento lateral y se limita la
fuerza tangencial mediante una elipse de fricción. Las constantes de
contacto representan suelo firme en la simulación.

La planta resuelve las seis coordenadas con un paso de 10 ms. El
control de misión de Simulink se actualiza cada 200 ms por ROS 2.
Para el apoyo se usa `contacto_orugas.hh`. El piloto registró cada
paso y repitió el perfil de avance, giro y parada con 5 ms.
En la misión se registran las reacciones y la pose a 5 Hz.
El giro de llegada se habilita a 24 mm. Se conserva esa fase y se
cierra la posición a 12 mm con una corrección longitudinal de hasta
0,035 m/s una vez alineada la guiñada.
Las superficies de protección conservan la colisión nativa contra
los muros. El contacto distribuido representa el conjunto de
eslabones de cada huella. No se identificó con mediciones físicas.

## Reproducción

Desde la raíz del proyecto y con los entornos de M13 instalados:

```bash
base='control cinematica dinamica'
s="$base/software/mision_m14"
anterior="$base/software/mision_m13"
m12="$base/estudios/js6300_m12"
m13="$base/estudios/js6300_m13"
out="$base/estudios/js6300_m14"

/usr/bin/python3 "$s/preparar.py" "$m12" "$out"
AETHER_GZ_UPDATE_RATE=600 ROS_DOMAIN_ID=92 "$anterior/ejecutar.sh" "$out" 190

/usr/bin/python3 "$s/preparar.py" "$m12" "$out/piloto" --variante contacto
/usr/bin/python3 "$s/preparar.py" "$m12" "$out/piloto_refinado" --variante contacto --paso .005
mkdir -p "$out/piloto/ros_logs" "$out/piloto_refinado/ros_logs"
AETHER_GZ_WORLD=js6300_m14.sdf AETHER_GZ_UPDATE_RATE=600 ROS_DOMAIN_ID=91 \
  "$anterior/gazebo_local.sh" "$PWD" "$out/piloto" 950
AETHER_GZ_WORLD=js6300_m14.sdf AETHER_GZ_UPDATE_RATE=600 ROS_DOMAIN_ID=91 \
  "$anterior/gazebo_local.sh" "$PWD" "$out/piloto_refinado" 1900

/usr/bin/python3 "$s/preparar.py" "$m12" "$out/prueba_lidar" --variante obstaculo
AETHER_GZ_UPDATE_RATE=600 ROS_DOMAIN_ID=93 "$anterior/ejecutar.sh" "$out/prueba_lidar" 12

/usr/bin/python3 "$s/preparar.py" "$m12" "$out/prueba_rgb" --variante sin_tarjeta
AETHER_GZ_UPDATE_RATE=600 ROS_DOMAIN_ID=93 "$anterior/ejecutar.sh" "$out/prueba_rgb" 12

mkdir -p docs/build
/usr/bin/python3 "$s/validar.py" "$out" "$m12" "$m13" docs/build/js6300_m14_resultados.tex
/usr/bin/python3 "$anterior/video.py" "$out" "$m12/campo_visual.npz"
./scripts/build_docs.sh
```

Los archivos de misión incluyen las consignas, las reacciones por oruga,
la pose, los 91 rangos por escaneo y las capturas nativas fechadas.
`contacto_orugas.pdf` y `senales_lazo_cerrado.pdf` se exportan de MATLAB.
El campo de OpenMC y las láminas de la geometría proceden del caso M12.
Las láminas de despiece y el inventario E04 conservan la revisión M13.
