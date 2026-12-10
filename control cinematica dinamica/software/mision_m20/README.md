# AETHER · Replanificación local con supervisión gamma

M20 utiliza la planta JS6300 de M18, con 2 kg y brazo en estiba. El
controlador ROS 2 recibe LiDAR, cámara, odometría e indicación gamma.
Proyecta los retornos al sello del LiDAR con interpolación de odometría.
Parte de la geometría permanente del recinto y añade la ocupación de
los obstáculos observados. Las cajas añadidas por el banco se excluyen
de la malla previa y sus dimensiones solo se leen en la verificación.
Se requieren tres barridos distintos, con intervalos de hasta 0,65 s,
para consolidar una nueva celda. La protección frontal sigue usando
el barrido vigente. La ocupación se conserva para obstáculos fijos.

El planificador compara una ruta corta, con penalización de proximidad
a la ocupación, y una ruta ponderada también por tasa de dosis
normalizada. Interpola la distancia a la ocupación para enlazar la pose
continua con la malla. Para cada opción usa el tramo próximo de 0,75 m,
la cota acumulada en los nueve canales y la reserva para el regreso.
La corrección del campo compara el dosímetro con la cota OpenMC filtrada
al mismo sello. Solo aumenta las previsiones cuando la lectura supera
esa cota. Un cambio a retirada queda enclavado. Cuando no se encuentra
un regreso admisible, la orden es cero.

Para cada ciclo, ROS 2 entrega a Simulink la orden, sus límites y el
permiso. Simulink devuelve la orden recortada o el paro, y ROS 2 la
publica con el sello de la planta. Gazebo espera la consigna de ese
ciclo para continuar. El intercambio usa archivos de una sola fila
y escritura atómica en el mismo directorio. Cualquier tiempo de espera
agotado inhibe el mando y termina el ensayo.

## Reproducir las corridas

Desde la raíz del proyecto, con MATLAB R2025b y el entorno local
de ROS 2 Jazzy y Gazebo Harmonic descrito en M17, usa un directorio
nuevo dentro del proyecto para cada una de las corridas.

```bash
base='control cinematica dinamica'
src="$base/software/mision_m20"
origen="$base/estudios/js6300_m18/recuperacion"
out="$base/estudios/js6300_m20_repeticion"
for caso in bloqueo_total obstaculo_simple obstaculos_alternos; do
  python3 "$src/preparar.py" "$origen" "$out/$caso" --caso "$caso"
done
python3 "$src/preparar.py" "$origen" "$out/obstaculo_presupuesto_bajo" \
  --caso obstaculo_simple --presupuesto-camara 1.8
ROS_DOMAIN_ID=124 bash "$src/ejecutar.sh" \
  "$out/bloqueo_total" "$out/obstaculos_alternos" \
  "$out/obstaculo_simple" "$out/obstaculo_presupuesto_bajo"
python3 "$src/verificar.py" "$out" --salida "$out/verificacion_m20.json" \
  --sensibilidad "$out/sensibilidad_dosimetro.json"
python3 "$src/documentar.py" "$out"
python3 "$src/video.py" "$out" "$out/aether_js6300_lazo_m20.mp4" \
  --fotogramas "$out"
```

La comprobación mide la separación respecto a las cajas del SDF, la
finalización de cada misión y la igualdad de los mandos entre los
tres registros. El video dibuja las alternativas del planificador
registradas durante el lazo. El color de radiación procede de la
capa OpenMC de visualización a 0,80 m. El cálculo conserva el campo
nativo por componente y el archivo de parámetros del ensayo.

Los presupuestos de 6,0 o 1,8 Gy(Si) para cámara y 8 Gy(Si) para los
demás canales corresponden al banco virtual. El expediente
`limites_comerciales.csv` separa estos datos de las especificaciones
de fabricante y los ensayos externos. La ocupación de los escenarios
M20 cubre obstrucciones estáticas del plano visto por el LiDAR.
