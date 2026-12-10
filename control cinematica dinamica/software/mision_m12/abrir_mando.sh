#!/usr/bin/env bash
set -euo pipefail
fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
salida=$(realpath -e -- "$fuente/../../estudios/js6300_m12")
exec /usr/bin/python3 "$fuente/mando.py" "$salida" "$@"
