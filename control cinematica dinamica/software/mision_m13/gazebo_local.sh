#!/usr/bin/env bash
set -euo pipefail
ulimit -c 0
proyecto=$(realpath -e -- "$1")
estudio=$(realpath -e -- "$2")
pasos=${3:-8000}
case "$estudio" in "$proyecto"/*) ;; *) exit 2 ;; esac
estudio_rel=${estudio#"$proyecto"/}
store=${AETHER_GZ_STORE:-/opt/robotica-sim-efr_al/engine/overlay2}
layer=${AETHER_GZ_LAYER:-}
if [[ -z $layer ]]; then
    for pc in "$store"/*/diff/opt/ros/jazzy/opt/gz_sim_vendor/lib/pkgconfig/gz-sim8.pc; do
        if [[ -f "$pc" ]]; then layer=${pc%%/diff/*}; break; fi
    done
fi
[[ -f "$layer/lower" ]]
root=$(mktemp -d /tmp/aether-gz-m13.XXXXXX)
trap 'rm -rf -- "$root"' EXIT
mkdir -p "$root/root" "$root/upper" "$root/work"
aether_lower="$layer/diff"
IFS=: read -ra parents < "$layer/lower" || true
for d in "${parents[@]}"; do aether_lower="$aether_lower:$(realpath "$store/$d")"; done
export proyecto root aether_lower estudio_rel pasos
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
export HOME=/tmp GZ_PARTITION="aether_m13_${ROS_DOMAIN_ID:-86}" GZ_IP=127.0.0.1
export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=6 GZ_SIM_RESOURCE_PATH=/aether
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-86} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
chroot "$root/root" /bin/bash -s <<'GAZEBO'
set -e
source /opt/ros/jazzy/setup.bash
for pc in /opt/ros/jazzy/opt/*/lib/pkgconfig; do
    export PKG_CONFIG_PATH="$pc${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
done
control="/aether/control cinematica dinamica/software"
source_dir="$control/mision_m13"
cd "/aether/$estudio_rel"
export ROS_LOG_DIR="$PWD/ros_logs"
cache="/aether/control cinematica dinamica/estudios/js6300_m13"
if [[ ! -f "$cache/libaether_lazo.so" || "$source_dir/lazo.cc" -nt "$cache/libaether_lazo.so" || "$source_dir/contacto_orugas.hh" -nt "$cache/libaether_lazo.so" ]]; then
    ros=/opt/ros/jazzy
    inc=(-I"$ros/include")
    for d in "$ros"/include/*; do
        if [[ -d "$d/${d##*/}" ]]; then inc+=(-I"$d"); fi
    done
    g++ -std=c++17 -O1 -fPIC -shared "${inc[@]}" "$source_dir/lazo.cc" \
        $(pkg-config --cflags --libs gz-sim8 gz-plugin2-register gz-transport13 gz-msgs10 gz-common5-graphics) \
        -L"$ros/lib" -lrclcpp -lrcl -lrmw -lrcutils -llibstatistics_collector -pthread \
        -lstatistics_msgs__rosidl_typesupport_cpp -lnav_msgs__rosidl_typesupport_cpp \
        -lgeometry_msgs__rosidl_typesupport_cpp -lsensor_msgs__rosidl_typesupport_cpp \
        -lstd_msgs__rosidl_typesupport_cpp -lrosgraph_msgs__rosidl_typesupport_cpp \
        -o "$cache/libaether_lazo.so"
fi
if [[ ! -x "$cache/aether_gz_servidor" || "$control/mision_m12/gazebo/servidor.cc" -nt "$cache/aether_gz_servidor" ]]; then
    g++ -std=c++17 -O1 "$control/mision_m12/gazebo/servidor.cc" \
        $(pkg-config --cflags --libs gz-sim8) -o "$cache/aether_gz_servidor"
fi
export GZ_SIM_SYSTEM_PLUGIN_PATH="$cache${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
"$cache/aether_gz_servidor" "${AETHER_GZ_WORLD:-js6300_m13.sdf}" "$pasos"
GAZEBO
NAMESPACE
