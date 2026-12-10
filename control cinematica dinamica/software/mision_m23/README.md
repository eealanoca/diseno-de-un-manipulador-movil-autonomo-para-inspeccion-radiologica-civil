# AETHER · Cruce móvil M23

El banco conserva el JS6300, 2 kg en estiba y el enlace de actuación
de Gazebo, ROS 2 y Simulink. `cruce_cercano` y `cruce_anticipado`
usan la misma caja colisionable, con distinto tiempo de cruce y
espacio lateral. El obstáculo se mueve con el reloj de Gazebo.
La posición que registra `obstaculo_gazebo.csv` sirve para cotejar
la prueba; el supervisor recibe barrido, pose y dosimetría.

El seguidor asocia grupos de retornos planares fuera del mapa del
recinto y estima su velocidad. El selector evalúa la huella de la
base sobre trayectorias locales. Los límites de dosis y la compuerta
de actuación conservan su autoridad. Las maniobras admitidas
reciben pesos normalizados a partir de sus costos. El máximo
determina la orden. Los pesos son las preferencias del controlador
en ese ciclo, con escala porcentual para la representación.

## Ejecución desde la raíz del proyecto

```bash
base='control cinematica dinamica'
src="$base/software/mision_m23"
out="$base/estudios/js6300_m23"
origen="$base/estudios/js6300_m18/recuperacion"
/usr/bin/python3 "$src/preparar.py" "$origen" "$out"
bash "$src/ejecutar.sh" "$out/cruce_cercano" "$out/cruce_anticipado"
/usr/bin/python3 "$src/verificar.py" "$out/cruce_cercano" "$out/cruce_anticipado" \
    --salida "$out/verificacion_m23.json"
```

`decision_m23.jsonl` conserva los pares candidatos, sus costos,
pesos y vetos, la consigna elegida y la orden aplicada. El archivo
`simulink_lazo/actuacion_simulink.csv` registra el acuse. La
verificación usa el contorno del obstáculo y el radio circunscrito
de la base. Interpola la posición de la base entre los registros
de control y expresa la holgura estimada en metros.

## Reproducción de profundidad

La segunda corrida de Gazebo reproduce las poses registradas y el
movimiento de la caja. Se reciben barridos multicapa por ROS 2 y se
conserva la imagen RGB de la primera corrida.

```bash
for caso in cruce_cercano cruce_anticipado; do
    nubes="$out/$caso/nube_3d"
    pasos=$(/usr/bin/python3 "$base/software/mision_m21/preparar_nube.py" "$out/$caso" "$nubes")
    AETHER_GZ_PARTITION="aether_m23_${caso}" \
        bash "$base/software/percepcion_m15/adquirir.sh" "$PWD" "$nubes" "$pasos"
done
MPLCONFIGDIR=/tmp/aether_m23_matplotlib \
    /usr/bin/python3 "$src/video_movil.py" "$out"
```

## Recorrido completo con dosimetría M24

Para el ensayo completo se prepara el cruce cercano en un directorio
nuevo con un horizonte de 180 s. El banco registra el paso por el
laberinto, la aproximación a la sala, la inspección y el regreso según
la autorización de dosis. La configuración nominal deja 6 Gy(Si) para
la cámara y 8 Gy(Si) como valor general.

```bash
mision="$base/estudios/js6300_m24"
mkdir -p "$mision"
python3 "$src/preparar.py" "$origen" "$mision" --caso cruce_cercano --horizonte 180
bash "$src/ejecutar.sh" "$mision/cruce_cercano"
python3 "$src/verificar_mision.py" "$mision/cruce_cercano"
bash "$src/adquirir_nube.sh" "$mision/cruce_cercano"
python3 "$src/validar_nube.py" "$mision/cruce_cercano"
MPLCONFIGDIR=/tmp/aether_m24_matplotlib \
    /usr/bin/python3 "$src/video_movil.py" "$mision" --mision-completa --caso cruce_cercano
```

La variante de presupuesto reducido tiene 1,8 Gy(Si) para la cámara
en `parametros.json` y usa el enlace directo de ROS 2 a Gazebo. Conserva
sus resultados bajo `presupuesto_reducido`. La lámina y su resumen
se generan desde los registros finales.

```bash
MPLCONFIGDIR=/tmp/aether_m24_matplotlib /usr/bin/python3 "$src/figuras_dosis.py" \
    "$mision/cruce_cercano" "$mision/presupuesto_reducido" \
    --salida "$mision/dosimetria_m24.pdf"
python3 "$src/documentar_m24.py" "$mision/dosimetria_m24.json" \
    "$mision/resultados_tesis.tex" cruce_cercano presupuesto_reducido
```

El video usa una sección del campo OpenMC a 0,80 m para la vista en
planta. La indicación de la sonda en Sv/h y su integral en Sv tienen
sus propias escalas. La dosis acumulada de la cámara, el presupuesto
y la reserva de regreso están en Gy(Si). El límite superior de
lectura es 1000 Sv/h. El presupuesto de simulación es un parámetro
de diseño del supervisor, a la espera de ensayos de componentes.

## Preferencias locales durante el retorno M25

La opción de preparación `--preferencias-retorno` habilita el selector
en los tramos de vuelta. El seguidor de hitos entrega una consigna de
referencia. El selector genera velocidades alcanzables alrededor de
esa orden, descarta las que pierden margen ante la ocupación y evalúa
las restantes con el mismo criterio de normalización. Simulink aplica
la consigna elegida. El supervisor conserva la autorización de dosis.
El control conserva el margen circular frente a la ocupación fija y
comprueba la separación de la caja sobre los ejes del rectángulo
orientado de la base y del rectángulo estimado de la caja.

```bash
regreso="$base/estudios/js6300_m25"
python3 "$src/preparar.py" "$origen" "$regreso" --caso cruce_cercano \
    --horizonte 180 --preferencias-retorno
bash "$src/ejecutar.sh" "$regreso/cruce_cercano"
python3 "$src/verificar_retorno.py" "$regreso/cruce_cercano"
bash "$src/adquirir_nube.sh" "$regreso/cruce_cercano"
python3 "$src/validar_nube.py" "$regreso/cruce_cercano"
python3 "$src/verificar_retorno.py" "$regreso/cruce_cercano" --nube
MPLCONFIGDIR=/tmp/aether_m25_matplotlib \
    /usr/bin/python3 "$src/video_movil.py" "$regreso" --caso cruce_cercano --retorno-m25
```

La distribución de traslación se dibuja en el piso. La visualización
indica los casos de giro, parada y acople, y distingue la maniobra
seleccionada de las demás admisibles. Los pesos cuantifican el criterio
del selector para las alternativas de ese ciclo.

Para mostrar una corrección entre dos cuadros se puede asociar el
ciclo a la última captura frontal vigente. El cuadro conserva los
sellos originales de cámara y nube, y el registro de sincronización
indica por separado el sello de control. `ajuste_m25.png` identifica
ese cuadro y `capturas_destacadas_m25.json` conserva sus datos.
