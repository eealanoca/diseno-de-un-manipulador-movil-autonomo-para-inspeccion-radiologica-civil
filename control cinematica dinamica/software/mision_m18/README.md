# Ensayos de saturación y recuperación de lectura

Se conserva la planta de Gazebo que se indica en `parametros.json`.
El banco ejecuta la Mirion emulada y el supervisor de avance de M17
como nodos ROS 2. El origen físico y el SDF de ejecución tienen
huellas SHA-256 en la configuración. La geometría visual de M18
incorpora el cable y la reserva del adaptador. El campo de OpenMC
y los presupuestos en Gy(Si) son iguales en los dos recorridos.

- `saturacion` impone una entrada instrumental de 1300 Sv/h
  desde 44,0 s. El filtro de primer orden actúa antes de saturar
  la indicación a 1000 Sv/h. La publicación sigue llegando en plazo,
  con estado `saturado`. Es una inyección en el emulador.
- `recuperacion` suprime publicaciones desde 44,0 s hasta
  47,4 s. La primera muestra operativa de la reconexión llega
  en la cuadrícula de publicación de 0,40 s.
- El supervisor ordena velocidad nula un ciclo al enclavar la
  retirada. Habilita el regreso por los hitos previos cuando
  dispone de LiDAR vigente y de reserva en el mapa. La sonda
  puede recuperar lecturas válidas durante la retirada y el
  supervisor conserva el retorno como única trayectoria autorizada.

Ejecutar desde la raíz del proyecto, con el entorno aislado local
de Gazebo Harmonic y ROS 2 Jazzy.

```bash
base='control cinematica dinamica'
estudio="$base/estudios/js6300_m18"
fuente="$base/software/mision_m18"
m17="$base/estudios/js6300_m17/nominal"
for caso in saturacion recuperacion; do
  /usr/bin/python3 "$fuente/preparar.py" "$m17" "$estudio/$caso" \
    --caso "$caso" --montaje "$estudio/montaje"
  ROS_DOMAIN_ID=113 "$base/software/mision_m17/ejecutar.sh" "$estudio/$caso"
done
/usr/bin/python3 "$fuente/verificar.py" "$estudio"
```

Las trazas conservan los tópicos y el formato de M17. En
`registro_ros_m17.csv`, `indicacion_Sv_h` solo contiene valores
válidos. `ultima_indicacion_Sv_h` conserva el último valor
recibido, incluso cuando se limita a techo o pierde vigencia.
`origen_dosimetria` distingue cuándo el permiso usa la indicación
junto con el mapa y cuándo sigue evaluando exclusivamente el mapa
para completar la retirada. Los ensayos virtuales mantienen fijo
el campo de referencia y conservan odometría y LiDAR.

Para regenerar las figuras y la tabla del capítulo III:

```bash
/usr/bin/python3 "$fuente/graficar.py" "$estudio" docs/build
./scripts/build_docs.sh
```

En la repetición con las mallas M18, la saturación a 1000 Sv/h
fue declarada a los 44,4 s y el giro de retirada se ordenó a
los 44,6 s. El ensayo de recuperación declaró caducidad a los
45,0 s. El primer paquete recuperado tuvo sello de 47,6 s y se
procesó a los 47,8 s. Los dos ensayos volvieron dentro de 9 mm.
