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
root=$(mktemp -d "$estudio/.aether-gz-m17.XXXXXX")
trap 'rm -rf -- "$root"' EXIT
mkdir -p "$root/root" "$root/upper" "$root/work" "$estudio/ros_logs"
aether_lower="$layer/diff"
IFS=: read -ra parents < "$layer/lower" || true
for d in "${parents[@]}"; do aether_lower="$aether_lower:$(realpath "$store/$d")"; done
export proyecto root aether_lower estudio_rel pasos mundo piloto
export AETHER_LAZO_M20=${AETHER_LAZO_M20:-0}
export AETHER_LAZO_M23=${AETHER_LAZO_M23:-0}
export AETHER_M20_DIRECTO=${AETHER_M20_DIRECTO:-0}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-98}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export AETHER_GZ_UPDATE_RATE=${AETHER_GZ_UPDATE_RATE:-600}
export GZ_PARTITION="aether_m17_${ROS_DOMAIN_ID}" GZ_IP=127.0.0.1
/usr/bin/time -f '%e %M' -o "$estudio/recursos_m17.time" \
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
rm -f -- estado_ejecucion.txt node_m17_listo.txt
args=()
if [[ -n "$piloto" ]]; then args+=("$piloto"); fi
revision=mision_m17
if [[ "$AETHER_LAZO_M20" == 1 ]]; then revision=mision_m20; fi
if [[ "$AETHER_LAZO_M23" == 1 ]]; then
    revision=mision_m23
    bash "$base/software/mision_m23/compilar_cruce.sh" "$base/software/mision_m23" "$PWD"
    export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD:$GZ_SIM_SYSTEM_PLUGIN_PATH"
fi
entorno_control=()
if [[ "$revision" != mision_m17 ]]; then
    entorno_control=(OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1)
fi
env "${entorno_control[@]}" python3 -u "$base/software/$revision/nodo_ros.py" "${args[@]}" > nodo_ros.log 2>&1 &
nodo=$!
trap 'kill -TERM "$nodo" 2>/dev/null || true; wait "$nodo" || true' EXIT
for ((i=0;i<240;i++)); do
    if [[ -f node_m17_listo.txt ]]; then break; fi
    if ! kill -0 "$nodo" 2>/dev/null; then tail -n 40 nodo_ros.log >&2; exit 4; fi
    sleep .1
done
[[ -f node_m17_listo.txt ]]
if ! "$cache/aether_gz_servidor" "$mundo" "$pasos" > gazebo_m17.log 2>&1 ||
   ! grep -qs 'Secuencia terminada' estado_ejecucion.txt; then
    tail -n 30 gazebo_m17.log nodo_ros.log >&2
    exit 5
fi
cat estado_ejecucion.txt
GAZEBO
NAMESPACE
