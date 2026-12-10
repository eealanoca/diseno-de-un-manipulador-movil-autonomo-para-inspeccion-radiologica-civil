# Manipulación autónoma en el JS6300

La revisión M26 aplica Double DQN para seleccionar incrementos cartesianos en
una transferencia de un cupón pasivo de 2 kg. El URDF y la pose de inspección
proceden de la misión M25. La lógica del supervisor fija los hitos, limita las
alternativas y acciona la unión virtual de la pinza en el banco. La referencia
articular se ejecuta con movimiento prescrito en Simscape Multibody.

La misión conserva la tracción ROS 2, Simulink y Gazebo. El supervisor M26
reconoce la inspección y autoriza una ventana para el brazo si la base está
quieta, la pose concuerda con la referencia de estación, el LiDAR y la sonda
siguen vigentes y el presupuesto permite preservar el regreso. La verificación
de la ventana utiliza la traza del brazo, con un reloj relativo al inicio de
fase 4. Los dos bancos se sincronizan por ese evento. El modelo de Gazebo
conserva el brazo consolidado en estiba durante el cálculo de la tracción.

## Reproducción desde la raíz del repositorio

Entrena o comprueba los pesos siguiendo [README_dqn.md](README_dqn.md).
Los comandos construyen y verifican la maniobra con el modelo exportado.

```bash
base='control cinematica dinamica'
src="$base/software/manipulacion_m26"
nav="$base/software/mision_m23"
out="$base/estudios/js6300_m26"
/usr/bin/python3 "$src/planificar_brazo.py" --pesos "$out/pesos_dqn_m26.npz" \
    --salida "$out/brazo"
matlab -batch "addpath(fullfile(pwd,'control cinematica dinamica','software','manipulacion_m26')); simular_brazo_m26(fullfile(pwd,'control cinematica dinamica','estudios','js6300_m26','brazo'),false);"
/usr/bin/python3 "$src/verificar_brazo.py" --salida "$out/brazo"
/usr/bin/python3 "$src/preparar_mision.py" "$base/estudios/js6300_m25/cruce_cercano" "$out/cruce_cercano"
ROS_DOMAIN_ID=168 bash "$nav/ejecutar.sh" "$out/cruce_cercano"
/usr/bin/python3 "$src/verificar_mision_m26.py" "$out/cruce_cercano"
ROS_DOMAIN_ID=169 bash "$nav/adquirir_nube.sh" "$out/cruce_cercano"
/usr/bin/python3 "$nav/validar_nube.py" "$out/cruce_cercano"
/usr/bin/python3 "$nav/verificar_retorno.py" "$out/cruce_cercano" --nube
/usr/bin/python3 "$src/graficar_trazas_brazo.py" "$out"
```

`resumen_brazo.json` fija la duración y las condiciones de estiba comprobadas.
La configuración M26 fija su SHA-256. `mision_manipulacion.json` registra la
ventana autorizada y `verificacion_m26.json` coteja consignas, inmovilidad,
presupuesto dosimétrico y fase terminal. El ensayo del brazo usa una unión
ideal para el cupón. El contacto de los dedos corresponde a otro banco.

## Reproducción de cámara y LiDAR con la estación

Estos comandos reutilizan la misión cerrada y la traza de Simscape.
El mundo integra desde el inicio dos soportes con placas y columna. El
cupón comienza en el soporte de toma y termina en el de entrega. Gazebo
reproduce las posiciones de la base, los seis eslabones y el cupón.
Los mensajes RGB y PointCloud2 pasan por ROS 2 a 5 Hz. El montaje
conserva el sello de la última imagen disponible si falta una captura RGB.

```bash
base='control cinematica dinamica'
src="$base/software/manipulacion_m26"
nav="$base/software/mision_m23"
out="$base/estudios/js6300_m26"
percepcion=$(mktemp -d build/reproduccion_estacion.XXXXXX)
pasos=$(/usr/bin/python3 "$src/preparar_percepcion.py" "$out/cruce_cercano" "$out/brazo" "$percepcion")
/usr/bin/python3 "$src/brazo_en_percepcion.py" "$out/cruce_cercano/aether_js6300_m23.urdf" "$out/brazo" "$percepcion"
ROS_DOMAIN_ID=173 AETHER_GZ_PARTITION=aether_estacion AETHER_GZ_UPDATE_RATE=35 \
    bash "$src/adquirir_percepcion_local.sh" "$PWD" "$percepcion" "$pasos"
/usr/bin/python3 "$src/verificar_percepcion.py" "$percepcion"
/usr/bin/python3 "$src/documentar_percepcion.py" "$percepcion" "$out"
media=$(mktemp -d /tmp/aether_estacion_video.XXXXXX)
/usr/bin/python3 "$nav/video_movil.py" "$out" --destino "$media" --caso cruce_cercano \
    --retorno-m25 --nubes "$(realpath "$percepcion")"
/usr/bin/python3 "$src/video_brazo.py" --salida "$out" --media-navegacion "$media" \
    --video-navegacion "$media/aether_js6300_mision_m25.mp4" --caso-nativo "$out/cruce_cercano" \
    --percepcion-nativa "$percepcion"
```

En el MP4, la vista exterior se acerca al agarre y al depósito y recupera
su encuadre antes del regreso. La planta de radiación, la cámara frontal,
el LiDAR y la dosimetría mantienen sus posiciones. Una franja muestra la
fase, los seis valores Q, los vetos y la última orden.
`verificacion_video_m26.json` registra los tiempos y el factor de zoom.
