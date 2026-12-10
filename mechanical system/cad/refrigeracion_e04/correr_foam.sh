#!/usr/bin/env bash
set -eo pipefail
foam_dir=${AETHER_OPENFOAM_DIR:-"$HOME/Documents/nuclear_works/openfoam14"}
caso=$(realpath -e -- "$1")
generador=$(realpath -- "$(dirname -- "${BASH_SOURCE[0]}")/caso_interior.py")
export OMP_NUM_THREADS=1
source "$foam_dir/etc/bashrc"
cd "$caso"
blockMesh > mallado.log 2>&1
checkMesh -allTopology -allGeometry > malla_control.log 2>&1
grep -q 'Mesh OK' malla_control.log
if [[ $# -eq 2 ]]; then
    /usr/bin/python3 "$generador" "$caso" --mapa-ducto "$2"
fi
foamRun > resolucion.log 2>&1
