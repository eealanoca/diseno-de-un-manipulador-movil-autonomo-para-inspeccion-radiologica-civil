#!/usr/bin/env bash
set -euo pipefail

fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
ws=${AETHER_PI_WORKSPACE:-"${HOME}/.local/state/aether/pi"}
ros=${AETHER_ROS_SETUP:-/opt/ros/jazzy/setup.bash}

if [[ ! -r "$ros" ]]; then
    printf 'Instale ROS 2 Jazzy en el equipo de destino. Falta %s.\n' "$ros" >&2
    exit 2
fi
set +u
source "$ros"
set -u
if [[ "${ROS_DISTRO:-}" != jazzy ]]; then
    printf 'Se requiere ROS 2 Jazzy.\n' >&2
    exit 2
fi
for ejecutable in colcon cc; do
    command -v "$ejecutable" >/dev/null || { printf 'Falta %s.\n' "$ejecutable" >&2; exit 2; }
done
mkdir -p -- "$ws/bin"
cc -std=c11 -O2 -Wall -Wextra -Werror -fPIC -shared \
    "$fuente/../src/aether_nav.c" -lm -o "$ws/bin/libaether_nav.so"
(
    cd -- "$ws"
    colcon build --base-paths "$fuente/../ros2" --packages-select aether_e02
)
install -m 0755 -- "$fuente/iniciar_banco.sh" "$ws/bin/iniciar_banco"
printf 'Arranque instalado en %s/bin/iniciar_banco\n' "$ws"
