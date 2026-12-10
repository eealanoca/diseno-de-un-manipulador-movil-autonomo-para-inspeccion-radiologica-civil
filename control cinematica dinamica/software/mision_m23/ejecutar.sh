#!/usr/bin/env bash
set -euo pipefail
fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export AETHER_LAZO_M23=1
exec bash "$fuente/../mision_m20/ejecutar.sh" "$@"
