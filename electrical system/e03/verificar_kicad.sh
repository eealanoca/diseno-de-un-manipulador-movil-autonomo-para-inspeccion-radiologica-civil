#!/usr/bin/env bash
set -euo pipefail
fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
raiz=$(cd -- "$fuente/../.." && pwd)
kicad=${KICAD_CLI:-kicad-cli}
entrada="$fuente/portadora/portadora_e03"
salida=${1:-"$raiz/electrical system/estudios/e03"}
mkdir -p "$salida/gerber"
salida=$(cd -- "$salida" && pwd)
"$kicad" version >"$salida/kicad_version.txt"
"$kicad" sch erc --severity-all --exit-code-violations --format json \
    -o "$salida/erc.json" "$entrada.kicad_sch"
"$kicad" pcb drc --severity-all --all-track-errors --schematic-parity --exit-code-violations \
    --format json -o "$salida/drc.json" "$entrada.kicad_pcb"
"$kicad" sch export netlist --format kicadxml -o "$salida/redes.xml" "$entrada.kicad_sch"
"$kicad" sch export pdf --default-font "Times New Roman" \
    -o "$salida/esquema_e03.pdf" "$entrada.kicad_sch"
"$kicad" pcb export pdf --mode-single --layers F.Cu,F.Silkscreen,Edge.Cuts \
    --no-property-popups -o "$salida/cobre_frontal.pdf" "$entrada.kicad_pcb"
"$kicad" pcb export pdf --mode-single --layers B.Cu,Edge.Cuts \
    --no-property-popups -o "$salida/cobre_posterior.pdf" "$entrada.kicad_pcb"
"$kicad" pcb export gerbers --layers F.Cu,B.Cu,F.Mask,B.Mask,F.Paste,F.Silkscreen,Edge.Cuts \
    -o "$salida/gerber/" "$entrada.kicad_pcb"
"$kicad" pcb export drill --format excellon --excellon-separate-th -o "$salida/gerber/" "$entrada.kicad_pcb"
for lamina in esquema_e03 cobre_frontal cobre_posterior; do
    pdfcrop --margins 4 "$salida/$lamina.pdf" "$salida/${lamina}_recorte.pdf"
done
(
    cd -- "$fuente/portadora"
    sha256sum portadora_e03.kicad_{sch,pcb,pro,dru} >"$salida/sha256_diseno.txt"
)
