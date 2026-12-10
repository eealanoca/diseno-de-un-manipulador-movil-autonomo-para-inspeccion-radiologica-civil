# Verificación de plataforma de AETHER E02

## Resultado observado

| Comprobación | Resultado |
| --- | --- |
| Plataforma disponible | Anfitrión x86_64 (dpkg amd64). Cuatro imágenes OCI legibles en el almacenamiento de simulación, todas linux/amd64. |
| Ejecución en Jazzy | Ubuntu 24.04 amd64 con el overlay local que incluye colcon y tf2_ros. Se compiló e instaló aether_e02 y se comprobó el prefijo de instalación. |
| ABI verificada | El ejecutable Python, la extensión rclpy y libaether_nav.so presentaron ELF64 little-endian e_machine 62. La biblioteca se cargó desde Python. |
| Banco con seudoterminal | Se comprobaron los 16 argumentos del arranque y se ejecutaron los nodos instalados. La prueba registró vigencia y caducidad de LiDAR, profundidad e IMU, la pérdida de telemetría USB y la emisión exclusiva de la orden segura S. |
| Comunicación entre procesos | El suscriptor independiente recibió el diagnóstico DDS en una red temporal aislada. La ejecución directamente en el sandbox había devuelto EPERM al crear sockets UDP. |
| ARM64 | El verificador rechazó el anfitrión x86_64 en el modo arm64. La prueba ARM64 queda pendiente. |

La búsqueda local de QEMU para AArch64, de un intérprete dinámico AArch64
y de un sistema Jazzy ARM64 no encontró esos recursos en las rutas de
aplicación, imágenes y cachés inspeccionadas. El registro binfmt visible
estaba vacío y las interfaces locales Docker no dieron acceso a la API.
No se identificó una Raspberry Pi disponible para ejecutar el ensayo.
La prueba no accedió a hosts remotos ni instaló paquetes.

## Repetir el banco observado

Desde la raíz del proyecto:

~~~bash
pi='control cinematica dinamica/software/e02/pi5'
unshare -Urn bash -c '
  set -e
  ip link set lo up
  ip link add vcan_aether type vcan
  ip link set vcan_aether up
  export AETHER_PI_VCAN_TEST=vcan_aether
  exec bash "$1" "$2"
' bash "$pi/ensayar_overlay_amd64.sh" /opt/robotica-sim-efr_al/engine/overlay2
~~~

El ensayo usa las capas existentes en modo de lectura con un directorio
de escritura temporal dentro del proyecto. La capa con tf2_ros y sus
ascendientes aportan el runtime de Jazzy. Esto evita duplicar la imagen.
Las dos corridas integradas tomaron 15,13 y 17,06 s, con un máximo
de 73.992 KiB de memoria pico. El overlay usó 2,5 MiB y el espacio
de trabajo 588 KiB. Pasaron cinco pruebas CAN y siete de la pasarela
Mirion. vcan entregó ocho retornos y ROS 2 publicó los grupos de dos
y seis ejes y su caducidad. El lanzamiento con ambos módulos
activados publicó los estados de CAN y Mirion a suscriptores
independientes.

## Criterio de cierre de ARM64

Con Ubuntu 24.04 y Jazzy ARM64 disponibles, ejecutar la preparación
del README y verificar el paquete instalado en el destino:

~~~bash
pi='control cinematica dinamica/software/e02/pi5'
ws="$HOME/.local/state/aether/pi"
source /opt/ros/jazzy/setup.bash
source "$ws/install/local_setup.bash"
python3 "$pi/verificar_plataforma.py" --workspace "$ws" --arquitectura arm64
~~~

El criterio exige que uname y dpkg indiquen aarch64 y arm64, que los tres
binarios sean ELF64 e_machine 183 y que el banco pase sobre la
instalación activa. Una máquina ARM64 emulada que ejecute los nodos
permite comprobar el runtime y sus bibliotecas. La prueba física
vuelve a comprobar DDS entre procesos, sensores, Teensy, CAN y la
adquisición Mirion con los equipos conectados y la actuación
controlada según el procedimiento de banco.
