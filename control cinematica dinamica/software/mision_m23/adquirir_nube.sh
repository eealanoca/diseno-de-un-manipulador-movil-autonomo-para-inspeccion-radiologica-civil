#!/usr/bin/env bash
set -euo pipefail
fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
proyecto=$(realpath "$fuente/../../..")
caso=$(realpath -e -- "$1")
nube=$(realpath -m -- "${2:-$caso/nube_3d}")
pasos=$(/usr/bin/python3 "$fuente/../mision_m21/preparar_nube.py" "$caso" "$nube")
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-126}"
export AETHER_GZ_PARTITION="${AETHER_GZ_PARTITION:-aether_m23_nube_$ROS_DOMAIN_ID}"
exec bash "$fuente/../percepcion_m15/adquirir.sh" "$proyecto" "$nube" "$pasos"
