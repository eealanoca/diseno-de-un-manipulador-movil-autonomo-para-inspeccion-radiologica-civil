# Control integrado de AETHER

El supervisor ROS 2 conserva la navegación, la percepción y la
dosimetría del JS6300. Fuera de la ventana de manipulación, Simulink
aplica permisos y límites de tracción y Gazebo devuelve la
odometría. Antes de habilitar el brazo, el supervisor comprueba el
acuse de velocidad nula y la pose de estación. Durante la ventana
autoriza hasta diez muestras articulares a 20 ms por cada ciclo
de misión a 200 ms. Solo reanuda la retirada después de confirmar
depósito y estiba medida.

Simscape Multibody carga el URDF 6R, con 2 kg equivalentes fijos
en el extremo. Double DQN usa el estado medido para proponer
incrementos cartesianos admisibles. El planificador convierte el
incremento a un nudo articular y construye la referencia quíntica.
Simulink calcula el par por dinámica inversa, PD y saturación.
Cada referencia nueva se activa en el ciclo siguiente. La
conmutación de la pinza es lógica y se verifica por hito cartesiano.

## Reproducir y verificar

Desde la raíz del proyecto, en un destino nuevo:

```bash
base='control cinematica dinamica'
src="$base/software/control_integrado"
caso="$base/estudios/control_integrado/repeticion"
/usr/bin/python3 "$src/preparar.py" "$caso" --recorrido completo
ROS_DOMAIN_ID=178 AETHER_GZ_UPDATE_RATE=250 bash "$src/ejecutar.sh" "$caso"
/usr/bin/python3 "$src/verificar.py" "$caso"
```

La opción `--recorrido estacion` inicia con la pose de inspección y
retorna al punto de paso inmediato. Cada sesión requiere un directorio
nuevo. Los resultados de estación y de ruta completa se conservan en
subdirectorios distintos. El escenario y el historial de la misión
anterior se usan como entradas.

El arranque usa MATLAB R2025b con Simulink, Simscape Multibody y
Robotics System Toolbox. El entorno de ROS 2 Jazzy y Gazebo Harmonic
es el mismo del JS6300, incluido su transporte local. En este banco
la planta de tracción de Gazebo integra el robot con brazo estibado.
La planta articular se integra en Simscape con base fija y conserva
la carga equivalente durante toda la maniobra. El soporte y la pinza
se modelan con hitos y orden lógica. Las dos plantas comparten
permiso y tiempo. La interacción física de la pinza con el objeto y
el acoplamiento de reacciones del brazo al casco no se verifican aquí.

## Canales y trazas

| Archivo o tópico | Contenido |
| --- | --- |
| `estado_brazo.csv` | Número de muestra, tiempo articular desde cero, seis posiciones y seis velocidades. |
| `referencia_brazo.csv` | Los dos primeros campos del estado, seis posiciones, seis velocidades, seis aceleraciones de referencia y banderas de pinza, término y protección. |
| `permiso_brazo.json` | Cupo máximo de muestras, permiso y pose de estación observada. El planificador fija el marco en el primer permiso válido. |
| `acuse_brazo.json` | Última muestra procesada, estado medido, orden de pinza y resultado del planificador. |
| `/aether/brazo/joint_states` | Estado de las seis juntas publicado por ROS 2 para cada acuse de misión. |
| `/aether/brazo/estado_control` | Fase, tiempo, estado de pinza y verificación del final. |
| `trafico_brazo.csv` | Posiciones, velocidades, referencias activas y nuevas, y par observado cada 20 ms. |
| `decisiones_en_linea.jsonl` | TCP reconstruido, hito, máscara, seis valores Q y acción elegida. |
| `acuses_ros.jsonl` | Última muestra aceptada dentro de cada intervalo de 200 ms. |
| `metricas_control_integrado.json` | Cotejo de los sellos, consignas, seguimiento y secuencia de toma, depósito y estiba. |

La figura y las tablas de la tesis se reproducen con `graficar.py`
indicando como primer argumento el directorio de salida y a
continuación los directorios de estación y ruta completa, en ese orden.
