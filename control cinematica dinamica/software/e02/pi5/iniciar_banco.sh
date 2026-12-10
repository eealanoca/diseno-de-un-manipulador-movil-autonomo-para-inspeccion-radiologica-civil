#!/usr/bin/env bash
set -euo pipefail

ws=${AETHER_PI_WORKSPACE:-"${HOME}/.local/state/aether/pi"}
ros=${AETHER_ROS_SETUP:-/opt/ros/jazzy/setup.bash}
for setup in "$ros" "$ws/install/local_setup.bash"; do
    if [[ ! -r "$setup" ]]; then
        printf 'Falta el entorno %s. Ejecute preparar_pi.sh.\n' "$setup" >&2
        exit 2
    fi
    set +u
    source "$setup"
    set -u
done
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-86}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONUNBUFFERED=1
config_can=()
if [[ -n "${AETHER_PI_CAN_CONFIGURACION:-}" ]]; then
    config_can+=("can_configuracion:=$AETHER_PI_CAN_CONFIGURACION")
fi
config_teensy=()
if [[ -n "${AETHER_PI_SERIAL:-}" ]]; then
    config_teensy+=("serial_device:=$AETHER_PI_SERIAL")
fi
exec ros2 launch aether_e02 banco_pi.launch.py \
    "lidar:=${AETHER_PI_LIDAR:-false}" "lidar_ip:=${AETHER_PI_LIDAR_IP:-192.168.0.10}" \
    "teensy:=${AETHER_PI_TEENSY:-false}" "${config_teensy[@]}" \
    "scan:=${AETHER_PI_SCAN:-/scan}" "depth:=${AETHER_PI_DEPTH:-/oak/stereo/image_raw}" \
    "imu:=${AETHER_PI_IMU:-/oak/imu/data}" \
    "can:=${AETHER_PI_CAN:-false}" "can_interfaz:=${AETHER_PI_CAN_INTERFAZ:-can0}" \
    "${config_can[@]}" \
    "mirion:=${AETHER_PI_MIRION:-false}" "mirion_host:=${AETHER_PI_MIRION_HOST:-127.0.0.1}" \
    "mirion_puerto:=${AETHER_PI_MIRION_PUERTO:-8765}" \
    "mirion_origen:=${AETHER_PI_MIRION_ORIGEN:-registro}" \
    "mirion_estado:=${AETHER_PI_MIRION_ESTADO:-"$ws/mirion_banco.json"}" \
    "mirion_sonda:=${AETHER_PI_MIRION_SONDA:-STHF-R-EM84483}" "$@"
