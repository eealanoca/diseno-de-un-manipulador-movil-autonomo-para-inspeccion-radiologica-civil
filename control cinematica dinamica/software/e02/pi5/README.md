# Computador embarcado U3

El paquete `aether_e02` se prepara para Raspberry Pi 5 con Ubuntu 24.04
ARM64 y ROS 2 Jazzy. El arranque de banco observa sensores y
enclavamientos. El puente USB transmite continuamente la orden segura
`S` y prescinde de la suscripción a `aether/orden_modo`. El nodo de
navegación E02 y las fuentes de Simulink permanecen disponibles en el
expediente. Para la puesta en marcha se mantiene interrumpida la
potencia a los accionamientos y se verifica la cadena cableada.

## Preparar el equipo

Configure [el repositorio oficial de ROS 2 Jazzy para Ubuntu 24.04](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst)
en el equipo de destino y compruebe que `dpkg --print-architecture`
indica `arm64`. Ejecute desde la raíz del proyecto:

```bash
sudo apt install ros-jazzy-ros-base ros-dev-tools build-essential
aether_soft='control cinematica dinamica/software/e02'
source /opt/ros/jazzy/setup.bash
# Solo en un equipo que carece de fuentes rosdep.
sudo rosdep init
rosdep update
rosdep install --from-paths "$aether_soft/ros2" --ignore-src -y
bash "$aether_soft/pi5/preparar_pi.sh"
export ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
"$HOME/.local/state/aether/pi/bin/iniciar_banco"
```

En otra terminal, cargue ROS 2 Jazzy y el mismo dominio. Compruebe el
arranque sin dispositivos:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /aether/diagnostico_banco --once
```

## Incorporar las señales

| Entrada | Procedimiento de banco | Resultado esperado |
| --- | --- | --- |
| Hokuyo UST-10LX | Instalar `ros-jazzy-urg-node`, conectar por Ethernet y ubicar la interfaz en la subred del LiDAR. Habilitar `lidar:=true` e indicar `lidar_ip:=<dirección>`. | `/scan` con marco `lidar_link`. El puerto previsto es TCP 10940. El diagnóstico caduca tras 0,40 s sin datos. |
| OAK-D Lite | Consultar la disponibilidad ARM64 de `ros-jazzy-depthai-ros-v3`. Iniciar `ros2 launch depthai_ros_driver_v3 rgbd_pcl.launch.py` y fijar `depth:=<tópico>` e `imu:=<tópico>` con los nombres que publique la revisión instalada. | Profundidad `16UC1` en mm o `32FC1` en m e IMU. Caducidad a 0,50 s y 0,30 s respectivamente. Comprobar el perfil y la IMU física. |
| Teensy 4.1 | Programar `seguridad_e02.ino` y cotejar las entradas según el esquema E02. Usar ruta estable de `/dev/serial/by-id` correspondiente al número de serie, con permiso de usuario. Habilitar `teensy:=true` e indicar `serial_device:=<ruta>`. | El puente escribe `S\n`, interpreta `E02,cadena,estiba,pestillo,permiso_orugas,permiso_brazo` y presenta `/aether/enlace_io`. Los permisos se desactivan al perder validez durante 70 ms. |

Referencias de los controladores: [urg_node](https://github.com/ros-drivers/urg_node/tree/ros2-devel)
y [DepthAI ROS](https://docs.luxonis.com/software-v3/depthai/ros/driver).
La edad en ROS corresponde al tiempo de recepción monótono en U3.
Antes de admitir movimiento, se debe comparar la edad de adquisición
con el sello del dispositivo, verificar el alineamiento de marcos en
`tf2` y cotejar el sentido de los sensores. El diagnóstico registra
la pérdida de muestras y el estado de los permisos sin autorizar
los mandos.

### Firmware

Instale la plataforma desde el
[índice Teensyduino de PJRC](https://www.pjrc.com/teensy/td_download.html)
en un puesto de programación disponible. Con Arduino CLI,
seleccione la placa Teensy 4.1 con USB serie:

```bash
arduino-cli board listall Teensy
arduino-cli compile --fqbn teensy:avr:teensy41 \
  "$aether_soft/teensy/seguridad_e02"
arduino-cli board list
```

Verifique las reglas USB de PJRC y cargue el programa desde Arduino IDE
o con el `upload` de Arduino CLI usando el puerto y la placa
cotejados. Registre la versión Teensyduino y el hash del firmware.

### Arranque desde la sesión

Para el espacio de trabajo predeterminado:

```bash
install -d "$HOME/.config/systemd/user" "$HOME/.config/aether"
install -m 0644 "$aether_soft/pi5/aether-banco.service" \
  "$HOME/.config/systemd/user/aether-banco.service"
cp -n "$aether_soft/pi5/banco_pi.env.example" "$HOME/.config/aether/banco_pi.env"
systemctl --user daemon-reload
systemctl --user enable --now aether-banco.service
journalctl --user -u aether-banco.service -b
```

Edite `banco_pi.env` con la dirección y el número de serie cotejados,
manteniendo deshabilitado cada equipo ausente. Si usa
`AETHER_PI_WORKSPACE` distinto, ajuste `ExecStart` en su unidad de
usuario. Inicie la cámara en el mismo dominio local. Detenga el
servicio con `systemctl --user stop aether-banco.service`.

## Verificación y alcance

```bash
source /opt/ros/jazzy/setup.bash
python3 "$aether_soft/pi5/verificar_banco.py"
```

Se ejecutó la prueba en Jazzy local con seudoterminal y nodos dentro
del mismo contexto. Comprobó el arranque sin señales, validez,
caducidad, pérdida de USB y que solo se transmite `S` ante una
orden ROS de descarga. El entorno restringió el transporte UDP.
Se comprobó asimismo la instalación de `aether_e02`, la
compilación de `libaether_nav.so` y la consulta `--show-args` del
arranque. Se reservan al banco físico ARM64 el descubrimiento
entre procesos y las pruebas de actividad de cada dispositivo.

En el ensayo virtual M18 se usan datos de dosimetría emulados.
Antes de integrar el dosímetro físico, se requiere confirmar
la alimentación, el accesorio USB y el software de Mirion
en Linux ARM64. La actuación física por CAN requiere verificar
el controlador SocketCAN, la versión de firmware OEM, escalas,
dirección, habilitación y realimentación en cada accionamiento
con la cadena de paro validada. La interfaz manual y la autónoma
se ensayarán con los permisos de movimiento y la parada
independiente del prototipo.

## Diagnóstico CAN y recepción Mirion

El lanzamiento de banco añade dos módulos opcionales. Con el PCAN
conectado y el bus preparado para lectura, ajuste
`AETHER_PI_CAN=true` y `AETHER_PI_CAN_INTERFAZ=can0`. Verifique el
perfil `can_r07_e02.json` contra la revisión y los identificadores del
equipo. El arranque publica diagnóstico y realimentación. La
transmisión MIT se comprueba en la red de banco.

Con un productor local de registros AETHER se puede activar
`AETHER_PI_MIRION=true` y conservar `AETHER_PI_MIRION_ORIGEN=registro`.
La Pi ingiere los mensajes y registra el estado. La arquitectura física,
sus requisitos y el contrato de datos figuran en [MIRION.md](MIRION.md).
Las pruebas y su alcance por arquitectura están en
[VERIFICACION_PLATAFORMA.md](VERIFICACION_PLATAFORMA.md).
