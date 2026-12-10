#!/usr/bin/env bash
set -euo pipefail
ulimit -c 0
fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
proyecto=$(realpath "$fuente/../../..")
estudio=$(realpath -e -- "$1")
case "$estudio" in "$proyecto"/*) ;; *) exit 2 ;; esac
estudio_rel=${estudio#"$proyecto"/}
piloto=${2:-}
if [[ -n "$piloto" && "$piloto" != --piloto-dds ]]; then
    printf 'Opción desconocida: %s\n' "$piloto" >&2
    exit 2
fi
read -r pasos mundo < <(/usr/bin/python3 - "$estudio" "$piloto" <<'PY'
from pathlib import Path
import json
import math
import sys
cfg = json.loads((Path(sys.argv[1]) / "parametros.json").read_text())
horizonte = 4 if sys.argv[2] else cfg.get("horizonte_s", 200)
print(math.ceil((horizonte + 2) / cfg["paso_gazebo_s"]), cfg["mundo"])
PY
)
store=${AETHER_GZ_STORE:-/opt/robotica-sim-efr_al/engine/overlay2}
layer=${AETHER_GZ_LAYER:-}
if [[ -z $layer ]]; then
    for pc in "$store"/*/diff/opt/ros/jazzy/opt/gz_sim_vendor/lib/pkgconfig/gz-sim8.pc; do
        if [[ -f "$pc" ]]; then layer=${pc%%/diff/*}; break; fi
    done
fi
[[ -f "$layer/lower" ]]
root=$(mktemp -d /tmp/aether-gz-m16.XXXXXX)
trap 'rm -rf -- "$root"' EXIT
mkdir -p "$root/root" "$root/upper" "$root/work" "$estudio/ros_logs"
aether_lower="$layer/diff"
IFS=: read -ra parents < "$layer/lower" || true
for d in "${parents[@]}"; do aether_lower="$aether_lower:$(realpath "$store/$d")"; done
export proyecto root aether_lower estudio_rel pasos mundo piloto
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-98}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export AETHER_GZ_UPDATE_RATE=${AETHER_GZ_UPDATE_RATE:-600}
export GZ_PARTITION="aether_m16_${ROS_DOMAIN_ID}" GZ_IP=127.0.0.1
/usr/bin/time -f '%e %M' -o "$estudio/recursos_m16.time" \
    unshare -Ur -m --fork --propagation private bash -s <<'NAMESPACE'
set -e
mount -t overlay overlay -o "userxattr,lowerdir=$aether_lower,upperdir=$root/upper,workdir=$root/work" "$root/root"
mkdir -p "$root/root/aether" "$root/root/dev/shm"
mount --bind "$proyecto" "$root/root/aether"
mount --rbind /proc "$root/root/proc"
mount --bind /dev/shm "$root/root/dev/shm"
for node in null zero urandom random; do
    touch "$root/root/dev/$node"
    mount --bind "/dev/$node" "$root/root/dev/$node"
done
export HOME=/tmp LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4 GZ_SIM_RESOURCE_PATH=/aether
export PYTHONDONTWRITEBYTECODE=1
chroot "$root/root" /bin/bash -s <<'GAZEBO'
set -e
source /opt/ros/jazzy/setup.bash
base="/aether/control cinematica dinamica"
cache="$base/estudios/js6300_m13"
# Los binarios son los mismos que utiliza M14.
if [[ ! -x "$cache/aether_gz_servidor" || ! -f "$cache/libaether_lazo.so" ]]; then
    printf 'Faltan los binarios del lazo M14 en estudios/js6300_m13.\n' >&2
    exit 3
fi
cd "/aether/$estudio_rel"
export ROS_LOG_DIR="$PWD/ros_logs"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$cache${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
rm -f -- estado_ejecucion.txt node_m16_listo.txt
args=()
if [[ -n "$piloto" ]]; then args+=("$piloto"); fi
python3 -u "$base/software/mision_m16/nodo_ros.py" "${args[@]}" > nodo_ros.log 2>&1 &
nodo=$!
trap 'kill -TERM "$nodo" 2>/dev/null || true; wait "$nodo" || true' EXIT
for ((i=0;i<240;i++)); do
    if [[ -f node_m16_listo.txt ]]; then break; fi
    if ! kill -0 "$nodo" 2>/dev/null; then tail -n 40 nodo_ros.log >&2; exit 4; fi
    sleep .1
done
[[ -f node_m16_listo.txt ]]
if ! "$cache/aether_gz_servidor" "$mundo" "$pasos" > gazebo_m16.log 2>&1 ||
   ! grep -qs 'Secuencia terminada' estado_ejecucion.txt; then
    tail -n 30 gazebo_m16.log nodo_ros.log >&2
    exit 5
fi
cat estado_ejecucion.txt
GAZEBO
NAMESPACE
