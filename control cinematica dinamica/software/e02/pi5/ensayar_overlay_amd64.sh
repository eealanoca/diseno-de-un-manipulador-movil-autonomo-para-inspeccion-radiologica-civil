#!/usr/bin/env bash
set -euo pipefail
ulimit -c 0

pi=$(cd -- "$(dirname -- "$0")" && pwd)
if [[ $# != 1 ]]; then
    printf 'Uso: bash %s <directorio local overlay2>\n' "$0" >&2
    exit 2
fi
store=$(realpath -e -- "$1")
tf=/opt/ros/jazzy/lib/python3.12/site-packages/tf2_ros/__init__.py
layer=
for marker in "$store"/*/diff"$tf"; do
    if [[ -f "$marker" ]]; then
        layer=$(printf '%s\n' "$marker" | sed "s|/diff$tf\$||")
        break
    fi
done
if [[ -z "$layer" || ! -f "$layer/lower" ]]; then
    printf 'No se encontró la capa Jazzy con tf2_ros.\n' >&2
    exit 2
fi
root=$(mktemp -d "$PWD/.aether-pi5-check.XXXXXX")
trap 'rm -rf -- "$root"' EXIT
mkdir -p "$root/root" "$root/upper" "$root/work"
aether_lower=$(printf '%s/diff' "$layer")
while IFS= read -r parent; do
    [[ -n "$parent" ]] || continue
    aether_lower="$aether_lower:$(realpath "$store/$parent")"
done < <(tr ':' '\n' < "$layer/lower"; printf '\n')
export aether_e02
aether_e02=$(dirname "$pi")
export aether_check="$root" aether_lower

/usr/bin/time -f 'tiempo=%e s memoria=%M KiB' timeout 45s unshare -Ur -m --fork --propagation private bash -s <<'NAMESPACE'
set -e
mount -t overlay overlay -o "userxattr,lowerdir=$aether_lower,upperdir=$aether_check/upper,workdir=$aether_check/work" "$aether_check/root"
base="$aether_check/root"
mkdir -p "$base/aether" "$base/dev/shm" "$base/dev/pts"
cp -a "$aether_e02" "$base/aether/"
mount --rbind /proc "$base/proc"
mount --bind /dev/shm "$base/dev/shm"
mount -t devpts -o newinstance,ptmxmode=0666,mode=0620 devpts "$base/dev/pts"
for node in null zero urandom random; do
    touch "$base/dev/$node"
    mount --bind "/dev/$node" "$base/dev/$node"
done
ln -sfn pts/ptmx "$base/dev/ptmx"
if [[ -n "${AETHER_PI_VCAN_TEST:-}" && ! -x "$base/usr/sbin/ip" ]]; then
    bin_ip=$(command -v ip)
    mkdir -p "$base/usr/sbin" "$base/aether/ip-libs"
    cp -- "$bin_ip" "$base/aether/ip-libs/ip"
    while read -r biblioteca; do
        cp -L -- "$biblioteca" "$base/aether/ip-libs/"
    done < <(ldd "$bin_ip" | awk '/=> \/.*\/lib(bpf|elf|mnl|bsd|md|cap|z)\./ {print $3}')
    cat >"$base/usr/sbin/ip" <<'IP'
#!/bin/sh
LD_LIBRARY_PATH=/aether/ip-libs exec /aether/ip-libs/ip "$@"
IP
    chmod 755 "$base/usr/sbin/ip"
fi
chroot "$base" /usr/bin/env -i PATH=/usr/sbin:/usr/bin:/bin HOME=/tmp PYTHONDONTWRITEBYTECODE=1 \
    AETHER_PI_WORKSPACE=/tmp/aether-pi5-check ROS_DOMAIN_ID=92 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    AETHER_PI_VCAN_TEST="${AETHER_PI_VCAN_TEST:-}" \
    RCUTILS_COLORIZED_OUTPUT=0 \
    /bin/bash -s <<'JAZZY'
set -e
pi='/aether/e02/pi5'
grep -E '^(ID|VERSION_ID)=' /etc/os-release
bash "$pi/preparar_pi.sh"
source /opt/ros/jazzy/setup.bash
source "$AETHER_PI_WORKSPACE/install/local_setup.bash"
python3 "$pi/verificar_plataforma.py" --workspace "$AETHER_PI_WORKSPACE" --arquitectura amd64
du -sh "$AETHER_PI_WORKSPACE"
(
    cd /aether/e02/ros2/aether_e02
    python3 -m unittest discover -s test -p 'prueba_mirion*.py' -v
)
if [[ -n "$AETHER_PI_VCAN_TEST" ]]; then
    python3 "$pi/verificar_can.py" --vcan "$AETHER_PI_VCAN_TEST" --ros
fi

opciones=()
if [[ -n "$AETHER_PI_VCAN_TEST" ]]; then
    opciones+=("can:=true" "can_interfaz:=$AETHER_PI_VCAN_TEST" "mirion:=true")
fi
timeout 15s "$AETHER_PI_WORKSPACE/bin/iniciar_banco" lidar:=false teensy:=false "${opciones[@]}" > /tmp/aether-launch.log 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true' EXIT
if timeout 10s ros2 topic echo /aether/diagnostico_banco diagnostic_msgs/msg/DiagnosticArray --once >/tmp/aether-echo.log 2>&1; then
    printf 'DDS entre procesos: primer diagnóstico recibido.\n'
    grep -m 3 -E 'name:|message:' /tmp/aether-echo.log
else
    printf 'DDS entre procesos: diagnóstico no recibido.\n'
    tail -n 5 /tmp/aether-launch.log
    tail -n 5 /tmp/aether-echo.log
    exit 1
fi
if [[ -n "$AETHER_PI_VCAN_TEST" ]]; then
    for tema in aether/banco/can/diagnostico aether/mirion/diagnostico; do
        timeout 5s ros2 topic echo "/$tema" diagnostic_msgs/msg/DiagnosticArray --once > /tmp/aether-diagnostico.log
        printf 'Arranque opcional comprobado: %s\n' "$tema"
    done
fi
JAZZY
du -sh "$aether_check/upper"
NAMESPACE
