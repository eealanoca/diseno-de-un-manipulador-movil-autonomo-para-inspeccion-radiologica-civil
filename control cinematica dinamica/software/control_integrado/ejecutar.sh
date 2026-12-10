#!/usr/bin/env bash
set -euo pipefail

fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
raiz=$(realpath "$fuente/../../..")
caso=$(realpath -e -- "$1")
[[ "$caso" == "$raiz/"* ]]
brazo="$caso/brazo_en_linea"
[[ -f "$brazo/aether_brazo_m26.urdf" && ! -e "$brazo/listo_brazo.txt" && ! -e "$brazo/permiso_brazo.json" ]]
[[ ! -e "$caso/simulink_lazo/listo.txt" && ! -e "$caso/simulink_lazo/solicitud.csv" ]]
cd "$raiz"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-177}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
maximo=$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["control_integrado"]["maximo_brazo_s"])' "$caso/parametros.json")
preferencias=$(mktemp -d /tmp/aether-control-en-linea.XXXXXX)
planificador=''
planta=''
limpiar() {
    if [[ -n "$planta" ]]; then kill -TERM "$planta" 2>/dev/null || true; fi
    if [[ -n "$planificador" ]]; then kill -TERM "$planificador" 2>/dev/null || true; fi
    if [[ -n "$planta" ]]; then wait "$planta" 2>/dev/null || true; fi
    if [[ -n "$planificador" ]]; then wait "$planificador" 2>/dev/null || true; fi
    rm -rf -- "$preferencias"
}
trap limpiar EXIT

/usr/bin/python3 -u "$fuente/planificador_brazo.py" "$brazo" --supervisado \
    --urdf "$brazo/aether_brazo_m26.urdf" --estacion "$brazo/escena.json" \
    --horizonte "$maximo" --espera 600 > "$brazo/planificador.log" 2>&1 &
planificador=$!

export AETHER_CARPETA_BRAZO="$brazo" AETHER_FUENTE_CONTROL="$fuente" AETHER_MAX_BRAZO="$maximo"
MATLAB_PREFDIR="$preferencias" matlab -batch \
    "addpath(getenv('AETHER_FUENTE_CONTROL')); simular_brazo_integrado(getenv('AETHER_CARPETA_BRAZO'),str2double(getenv('AETHER_MAX_BRAZO')),550);" \
    > "$brazo/simulacion.log" 2>&1 &
planta=$!
for ((i=0;i<720;i++)); do
    [[ ! -f "$brazo/listo_brazo.txt" ]] || break
    if ! kill -0 "$planta" "$planificador" 2>/dev/null; then
        tail -n 30 "$brazo/simulacion.log" "$brazo/planificador.log" >&2
        exit 3
    fi
    sleep .25
done
[[ -f "$brazo/listo_brazo.txt" ]] || { printf 'La planta articular no indicó disponibilidad.\n' >&2; exit 3; }
bash "$fuente/../mision_m23/ejecutar.sh" "$caso"
# Una ruta que omite la manipulación también debe liberar al simulador.
if [[ ! -f "$brazo/acuse_brazo.json" ]]; then
    printf '%s\n' '{"hasta_paso":0,"permiso":false}' > "$brazo/permiso_brazo.tmp"
    mv -- "$brazo/permiso_brazo.tmp" "$brazo/permiso_brazo.json"
fi
wait "$planificador"
planificador=''
wait "$planta"
planta=''
