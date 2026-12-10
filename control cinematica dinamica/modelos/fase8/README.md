# Sistema eléctrico y control de AETHER R07

Los parámetros, las entradas y los resultados corresponden al ensamblaje AETHER-M07-R07. El cálculo exige que el CAD y el URDF coincidan con los SHA-256 de las trazas articulares. Al actualizar el ensamblaje, regenere el URDF y las simulaciones de control R07 antes de recalcular el balance eléctrico.

## Arquitectura funcional

| Circuito | Alimentación e interfaz | Condición de diseño |
| --- | --- | --- |
| Batería EQ01 | 25,6 V nominales en el ejemplo, BMS y protección principal | 21,13 A a 20,50 V en la cota; verificar resistencia total, corriente de cortocircuito, energía útil y geometría dentro de 132 × 116 × 88 mm. |
| Convertidor y bus principal | CC/CC regulado a 24 V, precarga y confirmación del camino principal | 16,25 A de diseño. Mantener bloqueadas las ramas de carga durante la precarga y dimensionar la resistencia por potencia y energía de pulso. |
| Accionamientos | Orugas y J1 AK70-10, J2–J3 AK80-64, J4–J5 AK45-10, J6 AK40-10 | Ocho nodos CAN con órdenes y estados. Alimentación con ramales protegidos. La corriente por fase empleada en el modelo equivalente queda representada por un indicador de par. |
| Frenos J2/J3/J5 | Ramal de 24 V con salida independiente por bobina, lectura de corriente y confirmación de liberación | 11,35 A totales con bobinas a 20 °C y pulso de 150 ms. Tras confirmar el cierre del entrehierro, regular la corriente de sostenimiento y vigilar que la lectura sea plausible. |
| Frenos de orugas | Dos BFK458-06N con ramas electromagnéticas de 24 V, 20 W por freno | Aplicados durante manipulación. Permitir transitabilidad con el brazo recogido, frenado, el pestillo confirmado y ambos frenos de oruga liberados. |
| Motor de pinza | Pololu 5703, puente H de 24 V con medida de corriente | 2,70 A de bloqueo extrapolado para estimar la demanda de falla. Adoptar 0,675 A como límite preliminar continuo y medir corriente, fuerza y temperatura en ensayo. |
| Seguro de pinza | Kendrion H1686-R-F, 24 V, 3,6 W, con comprobación de pasador insertado y retirado | Mantener enclavado durante el traslado o la elevación. Liberarlo con base detenida, descarga apoyada, orden explícita y realimentación concordante. |
| LiDAR y cámara | UST-10LX, 24 V y Ethernet. OAK-D Lite, 5 V y USB | LiDAR 3,60 W y 10,80 W durante arranque. Cámara hasta 5,00 W según carga de procesamiento. |
| Control y comunicaciones | Rama auxiliar con telemetría de tensión y estados | 23 W reservados. La supervisión independiente debe poder desenergizar las salidas de liberación aunque la ejecución de control se interrumpa. |

La protección del bus motriz queda después del convertidor de 24 V. La precarga puentea ese contacto. La rama auxiliar se protege aparte para diagnóstico mientras haya batería. Las ramas de freno se abren por la cadena cableada de parada, caída del bus motriz o pérdida de permiso. Para el armario electrónico quedan por dimensionar protecciones por rama, cableado de potencia y señales, disipación, supresión inductiva y absorción de regeneración, incluida la posible apertura del BMS. Las curvas de protección deben coordinarse con la capacidad admisible de cable y conectores.

La secuencia de manipulación cargada comprueba la precarga, valida el par de sostén y el pestillo, confirma la liberación y habilita movimiento. El banco reproduce esa secuencia, siete condiciones de fallo y el rearme posterior al corte con paso de 1 ms. El frenado mecánico de los escenarios sigue las curvas de R07. Queda pendiente implementar la secuencia de tránsito y la de descarga en el banco del supervisor, junto con el enclavamiento físico entre modos. El diseño eléctrico presupone que los frenos de brazo y orugas se liberan en modos excluyentes.

## Reproducción

Ejecute desde la raíz con Python, NumPy y Matplotlib disponibles.

```bash
python3 'control cinematica dinamica/modelos/fase8/evaluar_r07.py'
MPLCONFIGDIR="$PWD/control cinematica dinamica/estudios/fase8/.matplotlib" \
  python3 'control cinematica dinamica/modelos/fase8/graficar_r07.py'
./scripts/build_docs.sh
```

Las salidas de `estudios/fase8` incluyen el resumen JSON, tres balances por instante, el registro del supervisor y la figura de la tesis. `--parametros` permite probar hipótesis con otro JSON. `--entrada` y `--destino` permiten aislar una iteración.

Desde la raíz de la sesión de MATLAB se pueden reconstruir los bancos nativos de Simulink y Simscape.

```matlab
addpath(fullfile(pwd,'control cinematica dinamica','matlab','fase8'));
generar_modelo_electromecanico_r07();
generar_alimentacion_r07();
```

La planta importada del URDF está documentada en `build/retencion_r07/urdf/aether_control_r07.slx`. El banco electromecánico reproduce las trazas para el balance y usa una planta diagonal parametrizable para el ensayo de sensibilidad de J2. Simscape resuelve la precarga y el transitorio R-L de J2 con bloques eléctricos. La hipótesis de inductancia es 30 mH. Tras ejecutar MATLAB, repita la generación de figuras y la compilación para incorporar sus curvas.

## Insumos de fabricante

- Corriente y par nominales a 24 V y comparativa de referencias AK. [CubeMars AK70-10](https://www.cubemars.com/goods.php?id=1031), [CubeMars AK80-64](https://www.cubemars.com/goods.php?id=1143).
- Corriente de bloqueo y criterio preliminar para régimen continuo. [Ficha del Pololu 5703](https://www.pololu.com/product/5703/specs), [recomendación de servicio de Pololu](https://www.pololu.com/product/5703/faqs).
- Consumo en funcionamiento y arranque de LiDAR, consumo máximo de cámara en el perfil declarado y potencia de solenoide. [Especificación del UST-10LX](https://www.hokuyo-usa.com/application/files/6716/8451/4574/Hokuyo_-_UST-10LX_-_Spec_Sheet_-_Final.pdf), [especificación del OAK-D Lite](https://docs.luxonis.com/hardware/products/OAK-D%20Lite), [ficha del H1686-R-F](https://www.kendrion.com/en/productfinder/group/product/linear-solenoids/h1686-r-f-24v-dc-100-ed).

Los coeficientes de pérdidas, el convertidor, la batería y la ocupación de CAN son hipótesis de ingeniería. La electrónica de seguridad, precisión de medida de corriente, aislamiento, EMC y respuesta radiológica requieren verificación posterior.

## Integración E01 y maniobra coordinada

La configuración común está en `mechanical system/cad/orugas6r/potencia_r07.json`. Reúne celdas, BMS, fusibles, relé CC, resistencia de precarga, hipótesis de fuente y perfil de maniobra. El ensamble editable E01 y sus insumos URDF están en `mechanical system/estudios/fase8_potencia`. El BOM identifica cada posición y su procedencia. La geometría de los componentes añadidos se modeló a partir de fichas y dimensiones de catálogo.

El comando se ejecuta desde la raíz con `AETHER_FREECAD_USR` apuntando al entorno FreeCAD existente.

```bash
LD_LIBRARY_PATH="$AETHER_FREECAD_USR/lib" \
PYTHONPATH="$AETHER_FREECAD_USR/lib" QT_QPA_PLATFORM=offscreen \
"$AETHER_FREECAD_USR/bin/python" 'mechanical system/cad/orugas6r/integrar_potencia_r07.py'
```

El ensayo se inicia desde la raíz en MATLAB.

```matlab
addpath(fullfile(pwd,'control cinematica dinamica','matlab','fase8'));
simular_coordinado_e01();
```

`aether_coordinado_e01.slx` conecta físicamente el robot 6R al suelo mediante una unión planar con tracción diferencial. La carga de 2 kg acompaña toda la secuencia. El supervisor comprueba estiba, llegada y reposo. La reacción de frenado de la base es equivalente y la retención de la carga se representa con su unión al efector. La maniobra se realiza a nivel con el contacto de oruga reducido a fuerzas y momentos en el plano.

La gráfica y la tesis se regeneran tras ejecutar MATLAB.

```bash
MPLCONFIGDIR="$PWD/control cinematica dinamica/estudios/fase8/.matplotlib" \
  python3 'control cinematica dinamica/modelos/fase8/documentar_e01.py'
./scripts/build_docs.sh
```

El ensayo de extracción corresponde a la puerta y cierres retirados y conexiones desacopladas. Los parámetros de cortocircuito de la fuente, la temperatura de operación y la coordinación física entre protecciones quedan para el banco con cableado real. El bus de 24 V se representa con un convertidor equivalente.
