#!/usr/bin/env bash
set -euo pipefail
fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
salida=$(realpath -e -- "$1")
temporal=$(mktemp -d /tmp/aether_ros_m12.XXXXXX)
trap 'rm -rf -- "$temporal"' EXIT
ros=${AETHER_ROS_PREFIX:-"$HOME/.local/MATLAB/R2025b/sys/ros2/glnxa64/ros2"}
/usr/bin/python3 "$fuente/ros_traza.py" "$salida" "$temporal"
inc=(-I"$ros/include")
for d in "$ros"/include/*; do
    if [[ -d "$d/${d##*/}" ]]; then inc+=(-I"$d"); fi
done
g++ -std=c++17 -O1 -Wall -Wextra "${inc[@]}" "$fuente/reproducir_ros.cpp" \
    -L"$ros/lib" -Wl,-rpath,"$ros/lib" -lrclcpp -lrcl -lrmw -lrcutils -llibstatistics_collector \
    -lstatistics_msgs__rosidl_typesupport_cpp -lnav_msgs__rosidl_typesupport_cpp \
    -lgeometry_msgs__rosidl_typesupport_cpp -lsensor_msgs__rosidl_typesupport_cpp \
    -lrosgraph_msgs__rosidl_typesupport_cpp -pthread -o "$temporal/reproducir"
export AMENT_PREFIX_PATH="$ros${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$ros/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_LOG_DIR="$temporal/log"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-83}
"$temporal/reproducir" "$temporal" > "$temporal/resultado.txt" 2> "$salida/ros_m12.log"
awk '/^\{"reloj":/{print}' "$temporal/resultado.txt" > "$salida/ros_m12.json"
awk '!/^\{"reloj":/{print}' "$temporal/resultado.txt" >> "$salida/ros_m12.log"
/usr/bin/python3 -m json.tool "$salida/ros_m12.json"
