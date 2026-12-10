#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 3 || ! $3 =~ ^[1-9][0-9]*$ ]]; then
    printf 'Uso: %s PROYECTO DESTINO PASOS\n' "$0" >&2
    exit 2
fi
proyecto=$(realpath -e -- "$1")
destino=$(realpath -e -- "$2")
base='control cinematica dinamica'
temporal=$(mktemp -d /tmp/aether-adquisicion.XXXXXX)
trap 'rm -rf -- "$temporal"' EXIT
proyecto_temporal="$temporal/proyecto"
caso_temporal=$(/usr/bin/python3 - "$proyecto" "$destino" "$proyecto_temporal" <<'PY'
from pathlib import Path
from shutil import copy2
import os
import sys
from xml.etree import ElementTree as ET

proyecto, destino, temporal = (Path(arg) for arg in sys.argv[1:])
destino_relativo = destino.relative_to(proyecto)
base = Path("control cinematica dinamica")
caso = temporal / destino_relativo


def copiar(ruta):
    relativa = ruta.relative_to(proyecto)
    salida = temporal / relativa
    salida.parent.mkdir(parents=True, exist_ok=True)
    copy2(ruta, salida)


mundo = destino / "mundo_percepcion.sdf"
arbol = ET.parse(mundo)
insumos = {mundo, destino / "poses_m14.txt"}
for nodo in arbol.iter("archivo_escena"):
    insumos.add(destino / nodo.text.strip())
for nodo in arbol.iter("uri"):
    ruta = Path(nodo.text.strip())
    if ruta.is_absolute():
        raise ValueError(f"El SDF requiere una URI relativa al caso. Ruta: {ruta}")
    insumos.add(destino / ruta)
for ruta in sorted({Path(os.path.normpath(ruta)) for ruta in insumos}):
    copiar(ruta)

for nombre in ("software/percepcion_m15/adquirir.sh", "software/percepcion_m15/percepcion.cc",
               "software/percepcion_m15/registrar.cc", "software/mision_m23/compilar_cruce.sh",
               "software/mision_m23/cruce_movil.cc", "estudios/js6300_m13/aether_gz_servidor"):
    copiar(proyecto / base / nombre)
print(caso)
PY
)

if bash "$proyecto_temporal/$base/software/percepcion_m15/adquirir.sh" "$proyecto_temporal" "$caso_temporal" "$3"; then
    for archivo in "$caso_temporal"/*; do
        nombre=${archivo##*/}
        if [[ -d "$archivo" ]] || ! cmp -s -- "$archivo" "$destino/$nombre"; then
            cp -a -- "$archivo" "$destino/"
        fi
    done
else
    estado=$?
    for registro in "$caso_temporal/puente.log" "$caso_temporal/registro.log"; do
        if [[ -f "$registro" ]]; then tail -20 -- "$registro" >&2; fi
    done
    exit "$estado"
fi
