#!/usr/bin/env bash
set -euo pipefail

if (( $# > 1 )); then
    printf 'Uso: %s [--dry-run | --install]\n' "$0" >&2
    exit 2
fi

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
conda_executable=${CONDA_EXE:-conda}
conda_base=$("$conda_executable" info --base)
if [[ -z ${CONDA_PKGS_DIRS:-} ]]; then
    export CONDA_PKGS_DIRS="$root/.conda/pkgs,$conda_base/pkgs"
fi
export CONDA_ALWAYS_YES=false

case "${1:---dry-run}" in
    --dry-run)
        plan_dir=$(mktemp -d "${TMPDIR:-/tmp}/aether-conda-plan.XXXXXXXX")
        trap 'rm -f -- "$plan_dir/specs.txt"; rmdir -- "$plan_dir"' EXIT
        "$conda_base/bin/python" -I -B -c '
from pathlib import Path
import sys
from conda.common.serialize import yaml_safe_load

manifest = yaml_safe_load(Path(sys.argv[1]).read_text())
print(*manifest["dependencies"], sep="\n")
' "$root/environment.yml" > "$plan_dir/specs.txt"
        "$conda_executable" create --prefix "$plan_dir/aether" --file "$plan_dir/specs.txt" \
            --override-channels --channel conda-forge --strict-channel-priority \
            --solver classic --repodata-fn current_repodata.json --no-default-packages --dry-run
        ;;
    --install)
        if [[ $(uname -s) != Linux || $(uname -m) != x86_64 ]]; then
            printf 'El bloqueo de paquetes corresponde a Linux x86_64.\n' >&2
            exit 2
        fi
        env_dirs=$("$conda_executable" config --show envs_dirs --json)
        "$conda_base/bin/python" -I -B -c '
import json
from pathlib import Path
import sys

for directory in json.load(sys.stdin)["envs_dirs"]:
    prefix = Path(directory) / "aether"
    if prefix.exists() or prefix.is_symlink():
        sys.exit(f"El entorno o ruta {prefix} ya existe. Se requiere un destino nuevo.")
' <<< "$env_dirs"
        exec "$conda_executable" create --name aether --quiet \
            --file "$root/environment-linux-64.lock" --no-default-packages
        ;;
    *)
        printf 'Uso: %s [--dry-run | --install]\n' "$0" >&2
        exit 2
        ;;
esac
