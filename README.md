# Diseño de un Manipulador Móvil Autónomo para Inspección Radiológica Civil

## Documentos

- [Paper · 8 páginas](./Paper_Diseño_de_un_Manipulador_Móvil_Autónomo_para_Inspección_Radiológica_Civil.pdf)
- [Preprint · 167 páginas](./Preprint_Diseño_de_un_Manipulador_Móvil_Autónomo_para_Inspección_Radiológica_Civil.pdf)
- [Presentación · 18 diapositivas](./Presentacion_Diseño_de_un_Manipulador_Móvil_Autónomo_para_Inspección_Radiológica_Civil.pdf)

### Abrir la presentación descargada

Descarga el repositorio completo y abre la presentación desde su carpeta raíz. El índice y las referencias están enlazados. Los botones del PDF apuntan a los documentos y modelos de la misma copia mediante rutas relativas. Si tu visor bloquea los enlaces a archivos locales, ábrelos desde este README. [Despiece CAD A1](./Preprint_Diseño_de_un_Manipulador_Móvil_Autónomo_para_Inspección_Radiológica_Civil.pdf#page=67) · [Modelo FreeCAD](./inventario_robot/despiece_robot_freecad.FCStd) · [Modelo Simulink](<./control cinematica dinamica/estudios/control_integrado/ruta_completa/brazo_en_linea/aether_brazo_lazo_cerrado.slx>)

Las diapositivas 5 y 15 muestran fotogramas enlazados a los videos completos. [Montaje](./video_montaje_robot.mp4) · [Misión](./video_mision.mp4)

Para seguir los enlaces entre archivos desde un lector PDF en el navegador, sirve la carpeta desde su raíz y abre la presentación en el listado local. [Listado local del repositorio](http://127.0.0.1:8000/)

```bash
python3 -m http.server 8000 --bind 127.0.0.1
```

## Video de la misión simulada

[![Vista animada de la transferencia con el brazo. Se muestran también la cámara, el LiDAR y la dosimetría.](./vista_previa_mision.gif)](./video_mision.mp4)

[Ver el video completo · 61,2 s](./video_mision.mp4)

El video reproduce la adquisición original con Double DQN. La corrida integrada posterior de 155 s se documenta en sus propias trazas. [Registros de la ruta completa](<./control cinematica dinamica/estudios/control_integrado/ruta_completa>)

## Video del montaje en Blender

[![Cierre del montaje con el robot ensamblado](./vista_previa_montaje.gif)](./video_montaje_robot.mp4)

La animación de Blender muestra el montaje CAD en siete etapas, desde el bastidor hasta el conjunto en estiba. Los primeros planos muestran la portadora de KiCad, las tarjetas de control y potencia, el tendido del arnés y la instalación de los sensores. Las fijaciones repetidas se montan por subconjunto. [Ver el montaje completo](./video_montaje_robot.mp4)

## Reproducción

Clona el repositorio y ejecuta el descargador con Python 3.11 o posterior y GitHub CLI autenticado en una cuenta con acceso. El descargador restaura los 11 archivos grandes en sus rutas de estudio y verifica su SHA-256. [Archivos grandes de la versión v1.0.0](https://github.com/eealanoca/diseno-de-un-manipulador-movil-autonomo-para-inspeccion-radiologica-civil/releases/tag/v1.0.0)

```bash
git clone https://github.com/eealanoca/diseno-de-un-manipulador-movil-autonomo-para-inspeccion-radiologica-civil.git
cd diseno-de-un-manipulador-movil-autonomo-para-inspeccion-radiologica-civil
python3 scripts/descargar_archivos_grandes.py
```

Los estudios conservan las rutas relativas de sus modelos y datos. Ejecuta los comandos en Bash desde esta carpeta. En el equipo de origen, los estudios comparten espacio con los archivos originales mediante enlaces duros. Antes de correr un simulador que sobrescriba archivos, copia la carpeta a un destino con espacio suficiente mediante `cp -a` o `rsync -a`. Conserva los enlaces simbólicos internos.

```bash
sha256sum --check --quiet SHA256SUMS
sha256sum --check --quiet SHA256_ESTUDIOS
```

## Verificar la evidencia del preprint

La carpeta `evidencia_revision/` incluye las tablas, trazas, mapas y dos verificadores. El archivo `LEEME.txt` describe qué contiene cada subcarpeta y cómo interpretar sus unidades. Los verificadores comparan los resultados publicados con los registros archivados. Las corridas nuevas requieren las herramientas de cada apéndice.

```bash
sudo apt install python3 python3-numpy python3-scipy
python3 evidencia_revision/verificar_mision.py
python3 evidencia_revision/verificar_campo.py
```

Los verificadores comparan 1818 pares de tasa y acumulado en estación y 6966 en ruta. La diferencia de los acumulados a la precisión exportada es 0 Gy(Si). El resultado reconstruido para la cota de cámara es 4,475454 Gy(Si). El verificador de campo coteja las tasas de mapa y los códigos de soporte de la interpolación.

## A. Cinemática, dinámica y control

En `evidencia_revision/control/` se encuentran los parámetros DH, las propiedades inerciales, las ganancias, los nudos y la traza de perturbación de J2. El apéndice especifica cómo reconstruir las transformaciones, los polos locales y el error de seguimiento, incluida la muestra del máximo tras el pulso.

Para ejecutar los bancos nativos se necesita MATLAB R2025b con Simulink, Simscape, Simscape Multibody y Robotics System Toolbox con licencia. La versión original de MATLAB fue 25.2.0.2998904. Comprueba los productos con `matlab -batch "ver"`. El banco con base anclada lee el URDF y los CSV de referencia en `mechanical system/estudios/retencion_r07/`. El banco coordinado lee además los modelos de montaje y potencia y las entradas enlazadas desde `build/retencion_r07/`.

```bash
matlab -batch "addpath(fullfile(pwd,'control cinematica dinamica','matlab','fase7_detalle')); simular_control_r07(fullfile(pwd,'mechanical system','estudios','retencion_r07'));"
matlab -batch "addpath(fullfile(pwd,'control cinematica dinamica','matlab','fase8')); simular_coordinado_e01('E02');"
```

Las llamadas actualizan los modelos y las trazas de sus carpetas. Para inspeccionar los bancos archivados, abre `mechanical system/estudios/retencion_r07/urdf/aether_control_r07.slx` y `control cinematica dinamica/estudios/fase9_e02/aether_coordinado_e02.slx`. El banco coordinado modela tracción equivalente y carga solidaria al efector. El lazo Gazebo de la misión se reproduce en F.

## B. Estación y contraste de aprendizaje

El banco usa CPU, Python 3.12, NumPy y SciPy. Los CSV de `evidencia_revision/aprendizaje/` contienen los casos, decisiones y resultados utilizados en el preprint. Comienza con la comparación que carga los pesos archivados y escribe resultados en un directorio vacío. El manifiesto de entrenamiento registra semillas, particiones e integridad de los pesos. El verificador de cálculo repite además el tramo de ajuste que se usa como ejemplo e inspecciona la prueba reservada.

```bash
src='control cinematica dinamica/software/manipulacion_m26'
estudio='control cinematica dinamica/estudios/js6300_m26'
drl=$(mktemp -d "${TMPDIR:-/tmp}/comparacion-drl.XXXXXX")
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 "$src/evaluar_comparacion.py" "$estudio" \
    --salida "$drl/archivados" --ensayos 120
python3 "$src/verificar_calculo_drl.py" "$estudio/comparacion_dqn"
```

Reentrena solo si se quiere repetir la selección de pesos. Cada red recibe 50 000 transiciones por semilla. El comando ajusta las dos variantes en cinco pares de semillas y requiere más tiempo que la evaluación. La opción `--curvas` añade la validación desglosada de los cortes.

```bash
python3 "$src/entrenar_comparacion.py" "$drl/entrenamiento" \
    --pasos 50000 --intervalo 10000 --semillas 13 29 47 61 79 --validacion 40
python3 "$src/evaluar_comparacion.py" "$estudio" \
    --protocolo "$drl/entrenamiento/protocolo_entrenamiento.json" \
    --salida "$drl/reevaluacion" --ensayos 120 --curvas
```

Consulta `README_dqn.md` en ese directorio de software para el banco que generó los pesos activos de la misión. El contraste comparativo de bancos reducidos y el seguimiento articular de la misión corresponden a protocolos diferentes.

## C. Simulaciones estructurales

En `evidencia_revision/estructura/` se suministran reacciones, sondas, factores de seguridad y fatiga por tramo. El apéndice permite cotejar el equilibrio, identificar el caso crítico y reconstruir su cálculo de fatiga.

Con Altair SimSolid 2024.1 y licencia activa, abre los proyectos `.ssp` de `mechanical system/simsolid/estudios_avanzados/`. Los proyectos nativos contienen cargas, apoyos, contactos y propiedades usados por el solucionador. El informe técnico de esa carpeta contiene los resultados exportados. Puedes revisar las sondas sin SimSolid abriendo `mechanical system/simsolid/r07/aether_sondas_vertical_2g.vtu` en FreeCAD FEM y seleccionando el campo nodal `Von_Mises_MPa`.

El archivo `R07_gravedad_integral.ssp` que el expediente cita como almacenado en un USB queda fuera de la copia porque no se encuentra en el proyecto local. Las exportaciones y resultados archivados de gravedad sí se conservan.

El conversor regenera un archivo VTU a partir del CSV entregado para revisar las sondas en su marco global.

```bash
simsolid='mechanical system/simsolid/estudios_avanzados/Nuevos_casos'
sondas=$(mktemp -d "${TMPDIR:-/tmp}/sondas-estructura.XXXXXX")
python3 'mechanical system/scripts/convertir_sondas_simsolid_freecad.py' convertir \
    "$simsolid/R07_sondas_Vertical_2g.csv" "$sondas/vertical_2g.vtu"
```

## D. Electricidad, protección y refrigeración

Las series de sobrecarga, cortocircuito y temperatura están en `evidencia_revision/electrotermica/`. El apéndice indica umbrales, variables y criterios para revisar las transiciones sin ejecutar el modelo.

### Portadora y protección

Usa KiCad 10.0.8 con `kicad-cli` en `PATH`, o fija `KICAD_CLI` a la ruta de la distribución portátil. El flujo requiere `pdfcrop` (`texlive-extra-utils`) y Ghostscript. Abre `electrical system/e03/portadora/portadora_e03.kicad_pro` para revisar el esquema y la tarjeta, o ejecuta las comprobaciones en un destino nuevo.

```bash
placa=$(mktemp -d "${TMPDIR:-/tmp}/verificacion-kicad.XXXXXX")
bash 'electrical system/e03/verificar_kicad.sh' "$placa"
ls "$placa"
```

El script genera los informes ERC y DRC, la lista de redes, planos PDF, Gerber y taladros. Compara `erc.json`, `drc.json` y `sha256_diseno.txt` con los resultados archivados de `electrical system/estudios/e03/`.

El ensayo reproducido en Simscape para la carcasa del convertidor usa
`electrical system/estudios/e03/aether_termica_e03.slx`. Para recalcular sus dos casos en la copia de trabajo, ejecuta el siguiente comando.

```bash
matlab -batch "addpath(fullfile(pwd,'electrical system','e03')); simscape_termica_e03;"
```

### Gabinete y CFD

Para inspeccionar los resultados archivados instala también `python3-matplotlib`. El archivo de los casos contiene mallas, diccionarios, registros y estados finales de OpenFOAM Foundation 14.

```bash
src='mechanical system/cad/refrigeracion_e04'
archivo='mechanical system/estudios/fase9_e04/casos_openfoam_e04.tar.gz'
cfd=$(mktemp -d "${TMPDIR:-/tmp}/gabinete-cfd.XXXXXX")
tar -xzf "$archivo" -C "$cfd"
mkdir "$cfd/exportacion"
MPLCONFIGDIR="$cfd" /usr/bin/python3 "$src/resultados.py" "$cfd" "$cfd/exportacion"
```

Para resolver de nuevo, instala OpenFOAM Foundation 14 y define `AETHER_OPENFOAM_DIR` con la raíz que contiene `etc/bashrc`. Genera y ejecuta primero el caso exterior de referencia en un directorio nuevo.

```bash
nuevo=$(mktemp -d "${TMPDIR:-/tmp}/gabinete-calculo.XXXXXX")
/usr/bin/python3 "$src/caso_foam.py" "$nuevo/fv_punto" --h 1.55 --caudal 8.03 --iter 400
bash "$src/correr_foam.sh" "$nuevo/fv_punto"
```

El `README.md` de `mechanical system/cad/refrigeracion_e04/` contiene los cuatro casos exteriores y el caso interior con el mapa de pared del exterior. Ensaya esa secuencia completa para reproducir el balance nominal, tolerancias, comparación de mallas y las figuras de temperatura.

## E. Campo fotónico de OpenMC

Instala OpenMC 0.16.0 en su propio entorno, por ejemplo con `conda create -n openmc_0_16_0 -c conda-forge openmc=0.16.0`. El ejecutable `openmc` y su módulo Python deben pertenecer al mismo entorno. El recálculo necesita la biblioteca fotónica HDF5 IRRADIUM como insumo externo. Define `OPENMC_CROSS_SECTIONS` con la ruta absoluta al índice XML de la biblioteca. Usar otros datos puede cambiar las tasas y la incertidumbre.

```bash
test -r "$OPENMC_CROSS_SECTIONS"
campo=$(mktemp -d "${TMPDIR:-/tmp}/calculo-campo.XXXXXX")
(
    source escenarios/js6300_m12/entorno.sh
    conda run -n openmc_0_16_0 python escenarios/gamma_iv/calcular_campo.py "$campo/piloto" \
        --datos "$OPENMC_CROSS_SECTIONS" --estado atascado --piloto --lotes 4 --particulas 2000
    conda run -n openmc_0_16_0 python escenarios/gamma_iv/calcular_campo.py "$campo/campo" \
        --datos "$OPENMC_CROSS_SECTIONS" --estado atascado --lotes 18 --particulas 25000
    conda run -n openmc_0_16_0 python escenarios/gamma_iv/calcular_campo.py "$campo/sumergido" \
        --datos "$OPENMC_CROSS_SECTIONS" --estado sumergido --lotes 18 --particulas 30000
)
```

El piloto comprueba el montaje de transporte con un presupuesto reducido. Para la revisión del preprint están disponibles los mapas NPZ archivados y el interpolador de verificación de esta guía. El apéndice de campo documenta posición, unidades, tasas y límites de cobertura.

## F. Dosimetría embarcada y misión integrada

La corrida original usa ROS 2 Jazzy, Gazebo Harmonic 8.15, GCC/G++ con C++17 y `pkg-config`. Para una instalación Jazzy en Ubuntu 24.04 o en una imagen equivalente, instala el metapaquete `ros-jazzy-ros-gz` desde los repositorios de ROS 2, junto con `build-essential`, `pkg-config` y NumPy. El lanzador archivado usa una imagen por capas y opera con `unshare`, OverlayFS y `chroot`. Consulta `control cinematica dinamica/software/mision_m17/ejecutar.sh` para la estructura del entorno. Exporta `AETHER_GZ_STORE` con la ruta local a `overlay2` y, si la detección no encuentra la imagen, `AETHER_GZ_LAYER` con la ruta al directorio de la capa. Esa capa debe incluir el archivo `lower` y el ROS de la imagen debe disponer de `/opt/ros/jazzy/setup.bash`. Una instalación nativa sin esas capas requiere adaptar ese lanzador al entorno local. El anfitrión requiere MATLAB en `PATH`, `time` y NumPy en `/usr/bin/python3`.

El lanzador usa `aether_gz_servidor` y `libaether_lazo.so` en `control cinematica dinamica/estudios/js6300_m13/`. Si los binarios archivados no están disponibles o no son compatibles con la imagen, el piloto de contacto documentado en `escenarios/js6300_m14/README.md` los construye con `software/mision_m13/gazebo_local.sh`. Compáralos con el estado de la imagen y recompílalos en la copia de trabajo.

Prueba primero la estación. `preparar.py` usa el historial, mundo SDF y URDF de `control cinematica dinamica/estudios/js6300_m26/`. El destino debe ser nuevo y tener la misma profundidad que los casos originales bajo `control cinematica dinamica/estudios/`. Las rutas relativas de las mallas dependen de esa profundidad.

```bash
src='control cinematica dinamica/software/control_integrado'
salidas=$(mktemp -d "$PWD/control cinematica dinamica/estudios/prueba-mision.XXXXXX")
/usr/bin/python3 "$src/preparar.py" "$salidas/estacion" --recorrido estacion
ROS_DOMAIN_ID=178 AETHER_GZ_UPDATE_RATE=250 bash "$src/ejecutar.sh" "$salidas/estacion"
/usr/bin/python3 "$src/verificar.py" "$salidas/estacion"
/usr/bin/python3 "$src/preparar.py" "$salidas/ruta" --recorrido completo
ROS_DOMAIN_ID=178 AETHER_GZ_UPDATE_RATE=250 bash "$src/ejecutar.sh" "$salidas/ruta"
/usr/bin/python3 "$src/verificar.py" "$salidas/ruta"
```

Para el cotejo usa `metricas_control_integrado.json`, los registros MATLAB y las trazas de supervisor, planta y brazo. Los resultados archivados están en `control cinematica dinamica/estudios/control_integrado/{estacion_nominal,ruta_completa}/`. Para cotejar los datos publicados, ejecuta `python3 evidencia_revision/verificar_mision.py`. Simscape integra el brazo con carga equivalente fija, mientras la toma y el depósito se confirman por hitos. El ensayo integrado no mide las fuerzas de contacto del agarre.

## G. CAD y planos de fabricación

El ensamblaje editable está en `mechanical system/estudios/fase9_e04/AETHER-R07-E04.FCStd`. Ábrelo en FreeCAD 1.1.3 para revisar el conjunto, las interfaces y el gabinete. El archivo `mechanical system/estudios/fase9_e04/modulo_termico_e04.step` contiene la geometría del módulo térmico.

El apéndice G incluye el despiece general G1 en A1 y las láminas G2 a G4 del gabinete, los sensores y las tarjetas en A3. El índice enlaza con los 95 planos vectoriales de fabricación en escala de grises. [Despiece general G1](./Preprint_Diseño_de_un_Manipulador_Móvil_Autónomo_para_Inspección_Radiológica_Civil.pdf#page=67) · [Plano G1 en FreeCAD](./inventario_robot/despiece_robot_freecad.FCStd) · [Tarjetas y procesador G4](./Preprint_Diseño_de_un_Manipulador_Móvil_Autónomo_para_Inspección_Radiológica_Civil.pdf#page=70) · [Inventario de posiciones](./inventario_robot/posiciones.csv)

## Comprobaciones realizadas

Se cotejaron 18 789 archivos de estudio por SHA-256 y 112 enlaces simbólicos internos. Se verificaron los dos PDF y se decodificaron los videos de misión y montaje.

Se cotejaron las integrales y tasas de la misión, se prepararon los dos casos de estación y ruta con sus mallas, y se reevaluaron los pesos archivados en 120 escenarios. Se observaron 118 éxitos con Double DQN, 119 con DQN y 119 con la regla cartesiana. También se convirtió la muestra estructural de 36 sondas a VTU y se regeneraron los gráficos de CFD desde los casos archivados. Estas comprobaciones usan insumos simulados.
