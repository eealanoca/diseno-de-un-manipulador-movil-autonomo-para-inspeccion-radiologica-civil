# AETHER M12

## Geometría y evidencias

El origen se toma en el piso de la celda. Los cuatro rieles de
producto avanzan en Y. Los centros de las dos hileras interiores
están en X = 6,55 y 7,88 m. La cara activa se sitúa en X = 7,215 m
en ambos estados. Su altura es de 0,90 m y su lado horizontal de
0,60 m va en Y. El eje vertical de la fuente atraviesa A–A en
Y = 5,95 m. El límite de uso es el gemelo digital.

Los resultados se escriben en `control cinematica dinamica/estudios/js6300_m12`.
Los campos se regeneran con el centro exacto y las semillas
481122 y 481123. La ventilación referencia la corrida M11
de la misma geometría de aire. En ese CFD se usan envolventes
de flujo que no dependen del ajuste transversal de 15 mm.
Se conserva un ejemplar de la entrada y el cálculo en `ventilacion`.

## Reproducción de la misión

Ejecutar desde la raíz. Usar la biblioteca local de fotones
con `OPENMC_CROSS_SECTIONS` y los entornos ya instalados.

```bash
source escenarios/js6300_m12/entorno.sh
out="$AETHER_ESTUDIO_IRRADIADOR"
mkdir -p "$out"
openmc_python="$HOME/anaconda3/envs/openmc_0_16_0/bin/python"
"$openmc_python" escenarios/gamma_iv/calcular_campo.py "$out/campo" \
  --datos "$OPENMC_CROSS_SECTIONS" --estado atascado --lotes 18 --particulas 25000
"$openmc_python" escenarios/gamma_iv/calcular_campo.py "$out/sumergido" \
  --datos "$OPENMC_CROSS_SECTIONS" --estado sumergido --lotes 18 --particulas 30000
/usr/bin/python3 'control cinematica dinamica/software/irradiador/escena.py'
/usr/bin/python3 'control cinematica dinamica/software/irradiador/mision_m04.py'
/usr/bin/python3 escenarios/gamma_iv/campo_visual.py "$out"
cp -a 'control cinematica dinamica/estudios/js6300_m11/ventilacion' "$out/"
export AETHER_M12="$PWD/control cinematica dinamica"
matlab -batch "d=getenv('AETHER_M12');addpath(fullfile(d,'matlab','irradiador'));simular_m04(fullfile(d,'estudios','js6300_m12'),false,'m12');"

/usr/bin/python3 escenarios/irasm/preparar_render.py
/usr/bin/python3 'control cinematica dinamica/software/irradiador/visualizar_gamma_iv.py' --solo-visor
/usr/bin/python3 escenarios/js6300_m10/planta_corte.py "$out"
/usr/bin/python3 escenarios/js6300_m10/verificar.py "$out"

src='control cinematica dinamica/software/mision_m12'
xvfb-run -a /usr/bin/python3 "$src/video.py" "$out"
"$src/ejecutar_ros.sh" "$out"
/usr/bin/python3 "$src/gazebo/preparar.py" "$out"
"$src/gazebo/ejecutar_local.sh" "$PWD"
/usr/bin/python3 "$src/verificar_mando.py" "$out"
/usr/bin/python3 "$src/mando.py" "$out"
```

La estación local se abre en `http://127.0.0.1:8765`.
Para desplazarse en manual, mantener pulsada una flecha.
El operador puede pausar, iniciar la misión automática,
parar y rearmar. El servidor limita órdenes de base a
0,22 m/s y 0,60 rad/s y aplica una vigencia de 250 ms.
El brazo se mantiene en estiba. La referencia automática
se reanuda desde la pose de pausa o se reinicia el ensayo
desde la base.

## Archivos de integración

| Salida | Origen y función |
|---|---|
| `aether_m12_multibody.slx` | `simular_m04.m`. Importa el URDF, incorpora las tres coordenadas de la base y prescribe seis juntas con T, posición, velocidad y aceleración. Mide par de reacción en cada junta. |
| `ros_m12.json` | `ejecutar_ros.sh` compila publicación y recepción Jazzy con reloj de simulación, odometría, seis juntas, LiDAR, cámara y consignas de referencia. |
| `gazebo/aether_m12.sdf` | `gazebo/preparar.py` genera mundo, geometría de robot en estiba y dos sensores en sus marcos URDF. |
| `gazebo/trayectoria_gazebo.txt` | Posiciones de base de Multibody con sello de tiempo. El complemento aplica su interpolación al cuerpo estibado. |
| `gazebo/aether_gz_servidor` y `libaether_reproducir.so` | Servidor limitado y complemento. Compilar con `gazebo/compilar.sh` en un entorno Gazebo Harmonic. |
| `sensores_m12.npz` y `camara_m12.npz` | LiDAR geométrico a 10 Hz, cámara RGB sintética de la misma traza y marcos de sensor. |
| `mision_aether_m12.mp4` | 42,25 s a reproducción ×4. Incluye planta y campo, vista 3D y campo, LiDAR y cámara frontal. |
| `mando_m12.json` | Pruebas de manual, caducidad, estiba, holgura, paro, rearme y vuelta a referencia. |
| `cad/inventario_ensamble_e04.csv` | Lista de instancias del CAD E04 con material, proceso, masa y origen de representación. |

ROS 2 procesa las trazas M12 publicadas con la biblioteca local
Jazzy. La reproducción Gazebo aplica la pose del mismo reloj
simulado a la geometría exportada. Gazebo Harmonic 8.15
completó 3400 pasos de 0,05 s, con 1698 barridos y
511 imágenes nativas verificadas en `gazebo/gazebo_m12.json`.
El modelo Multibody es de
movimiento prescrito. La percepción RGB y el LiDAR del video
se calculan con VTK y trazado geométrico. Los límites de radiación
pertenecen al ensayo virtual.

## Ensamble, despiece y tesis

El documento nativo es
`mechanical system/estudios/fase9_e04/AETHER-R07-E04.FCStd`.
Las láminas se regeneran con
`mechanical system/cad/ensamble_m12/extraer.py` en el Python de
FreeCAD 1.1.3 y `laminas.py` en el Python del sistema con VTK.
La extracción reemplaza las envolventes visuales por sus STEP
comerciales cuando el CAD las vincula e identifica las rutas
geométricas de cable. La explosión reúne sistemas y subconjuntos.
Los planos unitarios de fabricación se consultan en R07.

```bash
cad='mechanical system/estudios/fase9_e04/AETHER-R07-E04.FCStd'
fuente='mechanical system/cad/ensamble_m12'
"$AETHER_FREECAD_PYTHON" "$fuente/extraer.py" "$cad" "$out/cad"
xvfb-run -a /usr/bin/python3 "$fuente/laminas.py" "$out/cad"
./scripts/build_docs.sh
```
