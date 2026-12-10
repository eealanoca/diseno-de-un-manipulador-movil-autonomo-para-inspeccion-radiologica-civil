#!/usr/bin/env bash
set -euo pipefail
proyecto=$(realpath -e -- "$1")
modo=${2:-misión}
store=${AETHER_GZ_STORE:-/opt/robotica-sim-efr_al/engine/overlay2}
layer=${AETHER_GZ_LAYER:-}
if [[ -z $layer ]]; then
    for candidato in "$store"/*/diff/opt/ros/jazzy/opt/gz_sim_vendor/lib/pkgconfig/gz-sim8.pc; do
        if [[ -f "$candidato" ]]; then
            layer=${candidato%%/diff/*}
            break
        fi
    done
fi
[[ -f "$layer/lower" ]]
root=$(mktemp -d /tmp/aether-gz-m12.XXXXXX)
trap 'rm -rf -- "$root"' EXIT
mkdir -p "$root/root" "$root/upper" "$root/work"
export proyecto root modo
aether_lower="$layer/diff"
IFS=: read -ra parents < "$layer/lower" || true
for d in "${parents[@]}"; do aether_lower="$aether_lower:$(realpath "$store/$d")"; done
export aether_lower
unshare -Ur -m -n -p --fork --propagation private bash -s <<'NAMESPACE'
set -e
mount -t overlay overlay -o "userxattr,lowerdir=$aether_lower,upperdir=$root/upper,workdir=$root/work" "$root/root"
mkdir -p "$root/root/aether" "$root/root/dev/shm"
mount --bind "$proyecto" "$root/root/aether"
mount -t proc proc "$root/root/proc"
mount -t tmpfs -o size=160m tmpfs "$root/root/dev/shm"
for node in null zero urandom random; do
  touch "$root/root/dev/$node"
  mount --bind "/dev/$node" "$root/root/dev/$node"
done
ip link set lo up
export HOME=/tmp GZ_PARTITION=aether_m12 GZ_IP=127.0.0.1
export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 GZ_SIM_RESOURCE_PATH=/aether
chroot "$root/root" /bin/bash -s <<'GAZEBO'
set -e
source /opt/ros/jazzy/setup.bash
for pc in /opt/ros/jazzy/opt/*/lib/pkgconfig; do
  export PKG_CONFIG_PATH="$pc${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
done
base="/aether/control cinematica dinamica"
cd "$base/estudios/js6300_m12/gazebo"
bash "$base/software/mision_m12/gazebo/compilar.sh" "$PWD"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
if [[ "$modo" == piloto ]]; then
  ./aether_gz_servidor aether_m12.sdf 50
else
  ./aether_gz_servidor aether_m12.sdf 3400
fi
GAZEBO
NAMESPACE
