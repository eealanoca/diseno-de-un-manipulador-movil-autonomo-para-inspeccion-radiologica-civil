#!/usr/bin/env bash
set -euo pipefail

fuente=$(realpath -- "${BASH_SOURCE[0]}")
raiz=$(cd -- "$(dirname -- "$fuente")/../.." && pwd)
salida=$(realpath -m -- "${1:-$raiz/build/retencion_r07}")
serie=${2:-R07}
case "$serie" in
    R[0-9][0-9]) ;;
    *) printf 'Revisión no admitida: %s\n' "$serie" >&2; exit 2 ;;
esac

sufijo=${serie,,}
freecad=${AETHER_FREECAD_USR:?Indica la ruta usr de FreeCAD}
pdf_python=${AETHER_PLANOS_PYTHON:-/usr/bin/python3}
temporal=$(mktemp -d -- "$salida/.planos-$sufijo-XXXXXX")
trap 'rm -rf -- "$temporal"' EXIT
geometria="$temporal/geometria_planos_$sufijo.json"
pdf="$temporal/planos_$sufijo.pdf"

LD_LIBRARY_PATH="$freecad/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
PYTHONPATH="$freecad/lib${PYTHONPATH:+:$PYTHONPATH}" QT_QPA_PLATFORM=offscreen \
    "$freecad/bin/python" "$raiz/cad/orugas6r/extraer_planos_r07.py" \
    "$salida/AETHER-$serie.FCStd" "$salida/bom_$sufijo.csv" "$geometria"
"$pdf_python" "$raiz/cad/orugas6r/planos_r07.py" "$geometria" "$pdf" --fecha "${AETHER_FECHA_PLANOS:-2026-12-01}"

pdf_info=$(command -v pdfinfo || true)
if [[ -z $pdf_info ]] || ! "$pdf_info" -v >/dev/null 2>&1; then
    pdf_info=/usr/bin/pdfinfo
fi
conteo=$(LC_ALL=C "$pdf_info" "$pdf" | awk '/^Pages:/ {print $2}')
manifiesto="$temporal/verificacion_planos_$sufijo.json"
"$pdf_python" - "$manifiesto" "$conteo" "$serie" <<'PY'
import json
from pathlib import Path
from sys import argv

datos = json.loads(Path(argv[1]).read_text(encoding="utf-8"))
if not datos["revision"].endswith(argv[3]):
    raise SystemExit("La revisión solicitada difiere de la revisión en el CAD.")
if int(argv[2]) != datos["total_hojas"] or datos["cobertura_pct"] != 100.0:
    raise SystemExit("El PDF no concuerda con el manifiesto de planos.")
PY

mv -- "$geometria" "$pdf" "$temporal/indice_planos_$sufijo.csv" "$salida"
mv -- "$manifiesto" "$salida"
