# Política cartesiana de manipulación M26

El banco reducido entrena la selección de incrementos cartesianos en la
recogida y depósito de una pieza pasiva. La fase y el hito activo llegan
del supervisor. La red decide entre seis incrementos de 20 mm. El
último incremento de una dirección se recorta al error remanente. Se
considera alcanzado un hito cuando el error en cada eje es de hasta 4 mm.
La compuerta evalúa el recorrido del incremento y autoriza sus opciones
antes de elegir el mayor valor Q. El cierre y la apertura de pinza son
transiciones supervisadas.

Las quince entradas comprenden las tres componentes de `meta − TCP`
divididas por 0,24 m, seis indicadores de fase y seis permisos del
supervisor. La red tiene dos capas ocultas de 48 unidades ReLU. El
Double DQN selecciona la próxima acción con la red de entrenamiento y
la valora con la red objetivo. Se usa Adam con pérdida Huber y una
memoria de transiciones a partir de experiencias del propio agente.

La recompensa por incremento es −0,16 más 0,60 veces la reducción de
error L1 medida en pasos de 20 mm. Al completar un hito se suman 2
unidades. La tarea agrega 8 unidades al completarse y resta 4 al agotar
120 acciones. En algunos traslados se incluye una envolvente de
interferencia con dimensiones aleatorias e inflada 18 mm. Los ensayos
usan semillas reservadas y desplazan las poses inicial, de agarre y de
depósito en un intervalo horizontal de mayor amplitud que el conjunto
de ajuste. El banco representa geometría reducida. La tarea nominal
con el URDF verifica por separado la cinemática y la manipulación.

## Reproducción desde la raíz del proyecto

```bash
base='control cinematica dinamica'
src="$base/software/manipulacion_m26"
out="$base/estudios/js6300_m26"
OPENBLAS_NUM_THREADS=1 conda run -n aether python "$src/entrenar_dqn.py" "$out" \
    --episodios 900 --semillas 13 29 47 --validacion 40 --ensayos 120
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 "$src/verificar_dqn.py" "$out"
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 "$src/verificar_fallos_dqn.py" "$out"
/usr/bin/python3 "$src/graficar_dqn.py" "$out"
/usr/bin/python3 "$src/exportar_graficas_tex.py" "$out" docs/literatura/drl_m26/datos
bash scripts/build_docs.sh
```

El entrenamiento crea `pesos_dqn_m26.npz`, las tres tablas CSV de
entrenamiento, validación y ensayo pareado, y `metricas_dqn_m26.json`.
El verificador carga los pesos exportados y repite los ensayos de la
red seleccionada con la política de inferencia. El archivo
`verificacion_dqn_m26.json` conserva la huella SHA-256, las decisiones y
su tiempo de inferencia. El término de referencia convencional elige
el movimiento admisible en el eje de mayor error.

Las órdenes del brazo usan el eje longitudinal `+X`, el lateral `+Y` y
el vertical `+Z` del marco base. La clase `PoliticaDQN` recibe el error
en ese marco, el identificador de fase y la máscara actual de seis
permisos. Devuelve la acción elegida y los seis valores Q. Los valores
Q son retornos esperados descontados. La traza de ejecución debe
conservar los permisos para interpretar la comparación.

El diagnóstico repite los casos fallidos del contraste y guarda las
últimas direcciones de traslado y las visitas repetidas a una misma
posición en `diagnostico_fallos_dqn_m26.json`.

La tesis dibuja la arquitectura con PGF/TikZ y el mapa de Q con
PGFPlots. El exportador comprueba los pares del contraste, la selección
y la concordancia entre el registro de decisiones y la traza del brazo.
También calcula los resúmenes de ajuste por semilla y la diferencia
pareada de éxito. El anexo conserva la matriz numérica de decisiones.
[Neural networks en TikZ.net](https://tikz.net/neural_networks/) ·
[PGF/TikZ en CTAN](https://ctan.org/pkg/pgf) ·
[PGFPlots en CTAN](https://ctan.org/pkg/pgfplots)

## Contraste de DQN, Double DQN y la regla cartesiana

Las dos variantes comparten la arquitectura, la máscara, la recompensa
y los hiperparámetros. Se entrenan por cinco pares de semillas con
50 000 transiciones por red y validación codiciosa cada 10 000 en los
mismos 40 casos. La selección usa solo validación. Se eligen primero
los pesos de cada semilla y luego una red por método. El contraste usa
los 120 casos de la evaluación inicial, fuera del ajuste y selección.

```bash
base='control cinematica dinamica'
src="$base/software/manipulacion_m26"
estudio="$base/estudios/js6300_m26"
out="$estudio/comparacion_dqn"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
conda run -n aether python "$src/entrenar_comparacion.py" "$out" \
    --pasos 50000 --intervalo 10000 --semillas 13 29 47 61 79 --validacion 40
conda run -n aether python "$src/evaluar_comparacion.py" "$estudio" --curvas
python3 "$src/exportar_comparacion_tex.py" "$out" docs/literatura/drl_m26/datos/comparacion_politicas.tex
/usr/bin/python3 "$src/graficar_comparacion.py" "$out" docs/figuras
bash scripts/build_docs.sh
```

El entrenador requiere un directorio de destino nuevo para preservar
corridas anteriores. Si se desea una reproducción independiente, se
puede entrenar en otro directorio y pasar su manifiesto con
`evaluar_comparacion.py --protocolo` y un destino distinto con
`--salida`. Las latencias dependen del equipo y de la carga durante la
medición.

- `protocolo_entrenamiento.json`, `entrenamiento.csv` y
  `validacion.csv` registran las particiones, el ajuste, los cortes,
  los pesos elegidos y las huellas SHA-256.
- `validacion_por_condicion.csv` coteja los cortes a partir de los
  pesos exportados y desglosa el éxito según la presencia de caja.
- `comparacion_episodios.csv` conserva una fila por escenario y
  política. Los campos de fase cuentan hitos completados. Las
  distancias miden el segmento del TCP al obstáculo sin inflar. La
  caja inflada se usa para los vetos de traslado.
- `comparacion_decisiones.csv` reúne permisos, valores Q, segmentos
  cartesianos y recompensas por acción. El retorno observado se
  reconstruye hacia atrás con descuento 0,97 y retorno terminal cero.
- `comparacion_politicas.json` incluye el resultado por semilla,
  pares discordantes, Wilson, Clopper–Pearson simultáneo con
  Bonferroni, McNemar y el error Q por fase y desenlace.

Los cálculos de los lotes 1 y 3, el episodio reservado 200000 y los
errores Q publicados en el capítulo III se cotejan con
`verificar_calculo_drl.py`. El verificador se ejecuta con el directorio
`comparacion_dqn` como argumento y reproduce 520 transiciones de la
semilla 47 con el presupuesto original para fijar la exploración.

El plan nominal de Simscape y la reproducción de la misión emplean
los pesos originales de la red activa. En este contraste el TCP se
modela como un punto. El éxito de los hitos se evalúa por separado
del contacto geométrico. El contacto físico del agarre, las colisiones
de los eslabones y la latencia de ejecución requieren sus propios
ensayos.
