#!/usr/bin/env bash
set -euo pipefail

fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
raiz=$(realpath "$fuente/../../..")
cd "$raiz"
(( $# > 0 )) || { printf 'Indique las carpetas de los casos M20.\n' >&2; exit 2; }
casos=()
for entrada in "$@"; do
    caso=$(realpath -e -- "$entrada")
    [[ "$caso" == "$raiz/"* && -f "$caso/parametros.json" ]] || exit 2
    enlace="$caso/simulink_lazo"
    if [[ -f "$enlace/listo.txt" || -f "$enlace/solicitud.csv" ]]; then
        printf 'El intercambio debe empezar vacío en %s.\n' "$caso" >&2
        exit 2
    fi
    mkdir -p "$enlace"
    casos+=("$caso")
done

temporal=$(mktemp -d /tmp/aether-m20-simulink.XXXXXX)
trap 'rm -rf -- "$temporal"' EXIT
export MATLAB_PREFDIR="$temporal"
export AETHER_ACTUACION_LISTA
AETHER_ACTUACION_LISTA=$(printf '%s/simulink_lazo\n' "${casos[@]}")
export AETHER_LAZO_M20=1
export AETHER_M20_DIRECTO=0
export AETHER_GZ_UPDATE_RATE=${AETHER_GZ_UPDATE_RATE:-600}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-121}
matlab -batch "addpath(fullfile(pwd,'control cinematica dinamica','matlab','js6300')); casos=splitlines(string(getenv('AETHER_ACTUACION_LISTA'))); for c=casos(:).'; ejecutar_actuacion_m20(c,0.2); end" \
    >"${casos[0]}/ejecucion_matlab_m20.log" 2>&1 &
actuacion=$!
trap 'kill -TERM "$actuacion" 2>/dev/null || true; wait "$actuacion" 2>/dev/null || true; rm -rf -- "$temporal"' EXIT
for caso in "${casos[@]}"; do
    for ((i=0;i<600;i++)); do
        [[ -f "$caso/simulink_lazo/listo.txt" ]] && break
        if ! kill -0 "$actuacion" 2>/dev/null; then
            tail -n 40 "${casos[0]}/ejecucion_matlab_m20.log" >&2
            exit 3
        fi
        sleep .25
    done
    [[ -f "$caso/simulink_lazo/listo.txt" ]]
    printf 'Iniciando %s con actuación Simulink.\n' "${caso##*/}"
    bash "$fuente/../mision_m17/ejecutar.sh" "$caso"
done
wait "$actuacion"
trap 'rm -rf -- "$temporal"' EXIT
