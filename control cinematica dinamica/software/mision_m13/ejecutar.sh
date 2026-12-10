#!/usr/bin/env bash
set -euo pipefail
fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(realpath "$fuente/../../..")
out=$(realpath -e -- "$1")
horizon=${2:-225}
read -r steps AETHER_GZ_WORLD < <(/usr/bin/python3 - "$out" "$horizon" <<'PYCONFIG'
from pathlib import Path
import json
import math
import sys
cfg = json.loads((Path(sys.argv[1]) / "parametros.json").read_text())
print(math.ceil((float(sys.argv[2])+3)/cfg["paso_gazebo_s"]), cfg.get("mundo","js6300_m13.sdf"))
PYCONFIG
)
export AETHER_GZ_WORLD
cd "$repo"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-86}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_STATIC_PEERS=127.0.0.1
export AETHER_M13_OUT="$out" AETHER_M13_HORIZON="$horizon"
export ROS_LOG_DIR="$out/ros_logs"
log="$out/ejecucion_gazebo.log"
mkdir -p "$ROS_LOG_DIR"
rm -f -- "$out/estado_ejecucion.txt"
/usr/bin/time -f '%e %M' -o "$out/recursos_gazebo.txt" \
    "$fuente/gazebo_local.sh" "$repo" "$out" "$steps" >"$log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true' EXIT
for ((intento=0;intento<720;intento++)); do
    if grep -q 'Gazebo Harmonic, iteraciones' "$log"; then break; fi
    if ! kill -0 "$pid" 2>/dev/null; then tail -30 "$log" >&2; exit 1; fi
    sleep .25
done
/usr/bin/time -f '%e %M' -o "$out/recursos_simulink.txt" \
    matlab -batch "addpath(fullfile(pwd,'control cinematica dinamica','matlab','js6300')); ejecutar_m13(getenv('AETHER_M13_OUT'),str2double(getenv('AETHER_M13_HORIZON'))); if str2double(getenv('AETHER_M13_HORIZON'))>20, graficar_m13(getenv('AETHER_M13_OUT')); end" \
    >"$out/ejecucion_simulink.log" 2>&1
wait "$pid"
tail -n 1 "$out/estado_ejecucion.txt"
