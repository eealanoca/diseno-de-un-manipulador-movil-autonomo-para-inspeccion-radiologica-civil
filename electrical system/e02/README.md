# AETHER E02 · potencia, protección, instrumentación y navegación

| Entregable | Ruta relativa al repositorio |
| --- | --- |
| Configuración, geometría nominal de módulos y fuentes | electrical system/e02/configuracion_e02.json |
| Portadora editable y redes de conexión | electrical system/e02/portadora_e02.kicad_pcb y conexiones_portadora.csv |
| Selección eléctrica y trazas | electrical system/estudios/e02 |
| Ensamble E02, URDF y rutas de arnés | mechanical system/estudios/fase9_e02 |
| Control, interfaz ROS 2 y Teensy | control cinematica dinamica/software/e02 |
| Plantas y ensayos | control cinematica dinamica/matlab/fase8 y fase9 |
| Esquemas y asignaciones de bornes | Anexo Esquemas eléctricos, arnés y adquisición E02 de la tesis |

## Reproducción

La configuración del CAD y las simulaciones usa SI. Para el CAD se indica el directorio usr del FreeCAD ya disponible mediante AETHER_FREECAD_USR.

~~~bash
LD_LIBRARY_PATH="$AETHER_FREECAD_USR/lib" \
PYTHONPATH="$AETHER_FREECAD_USR/lib" QT_QPA_PLATFORM=offscreen \
"$AETHER_FREECAD_USR/bin/python" \
'mechanical system/cad/orugas6r/integrar_e02.py'
python3 'electrical system/e02/generar_portadora.py'
~~~

Desde la raíz en MATLAB R2025b, los tres ensayos se ejecutan con Simulink y Simscape disponibles. El primero guarda escenarios del lado batería y lado 24 V con topologías equivalentes. El segundo compila el MEX, y el tercero importa el URDF E02 y reproduce la maniobra 6R de 2 kg.

~~~matlab
addpath(fullfile(pwd,'control cinematica dinamica','matlab','fase9'));
addpath(fullfile(pwd,'control cinematica dinamica','matlab','fase8'));
simular_fallos_e02();
simular_navegacion_e02();
simular_coordinado_e01("E02");
~~~

~~~bash
export MPLCONFIGDIR="$PWD/control cinematica dinamica/estudios/fase8/.matplotlib"
python3 'electrical system/e02/documentar_e02.py'
./scripts/build_docs.sh
~~~

## Software y equivalencias

El núcleo C se ejecutó con MEX en Simulink y se compiló como biblioteca compartida. Recibe rangos frontales, IMU, encoders, edades, meta y permisos. El nodo ROS 2 usa el mismo núcleo mediante ctypes. Recibe LaserScan, Image, Imu y JointState, y publica odometría, transformada, consigna acotada y diagnóstico. El planificador opcional consume un OccupancyGrid alineado con odom, infla obstáculos y busca rutas sin cruzar diagonales entre esquinas ocupadas.

El adaptador USB CDC conecta la aplicación con la propuesta Teensy. La rutina de supervisión se compiló y probó en el anfitrión. El firmware Arduino/Teensy se entrega como fuente. El códec para CubeMars se probó con paquetes de referencia. El envío físico a los motores queda condicionado a cotejar versión, escalas, identificadores, sentido y watchdog de cada accionamiento. La configuración inicial debe conservar los retornos de batería y 24 V separados.

ROS 2 Jazzy requiere Raspberry Pi 5 con Ubuntu 24.04 arm64, urg_node, depthai_ros_driver_v3 y SocketCAN. El package se compila con colcon donde exista ese entorno. La configuración ROS del controlador de cámara debe confirmar los temas de profundidad e IMU reales de la versión. El software del planificador espera un mapa ya publicado. La máquina de estados de manipulación y la navegación sensorial se ensayaron en bancos distintos. Las pruebas de despliegue, sincronización de marcas, navegación con SLAM, detección espectrométrica y puesta en marcha física quedan pendientes.

## Condiciones de ingeniería

- El BMS usa parámetros de disparo de simulación. Cotejar y medir el lote. El fusible MRBF usa curva de sensibilidad. Las aperturas del ESX10 son escenarios de catálogo y el convertidor se representa con reintentos parametrizados.
- Las guías CAD son corredores del eje del arnés, con posiciones nominales de entrada y salida. Las holguras, conectores apareados, radios pendientes y anclajes se detallan al confeccionar el arnés. La resistencia térmica objetivo exige validar disipación a través del montaje.
- La portadora está en revisión preliminar. La huella principal toma cotas del plano inferior del fabricante. Confirmar corte del contorno, EMC, corriente y conexiones de C1, C2 y C3 antes de liberar la placa. Hacen falta ERC/DRC nativos, verificación térmica y revisión de fabricación.
- Los contactos de maniobra se describen por función. El circuito físico de seguridad requiere prueba de soldadura de contactos, retorno de estado guiado y tiempo de desenergización. La validación de frenos, protección y mando real se realiza sin carga antes de asumir una operación con 2 kg.

## Comprobaciones repetibles

~~~bash
python3 'control cinematica dinamica/software/e02/verificar_e02.py'
~~~

La prueba registra las huellas de geometría y de la planta, verificación de seis corredores, ocho fallos, planificador de mapa, supervisor y codificación CAN. El nodo de navegación espera una fuente de permiso de aplicación en aether/autorizacion, un rearme por flanco y los estados de cada sensor. El puente de E/S publica el estado físico y la disponibilidad de cada modo. La autoridad de permisos se fija en el supervisor de la instalación antes del despliegue.
