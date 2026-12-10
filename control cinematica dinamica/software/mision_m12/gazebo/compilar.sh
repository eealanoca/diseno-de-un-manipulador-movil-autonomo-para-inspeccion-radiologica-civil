#!/usr/bin/env bash
set -euo pipefail
fuente=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
destino=$(realpath -e "$1")
g++ -std=c++17 -fPIC -shared -O1 "$fuente/reproducir.cc" \
   $(pkg-config --cflags --libs gz-sim8 gz-plugin2-register gz-transport13 gz-msgs10) \
   -o "$destino/libaether_reproducir.so"
g++ -std=c++17 -O1 "$fuente/servidor.cc" $(pkg-config --cflags --libs gz-sim8) \
   -o "$destino/aether_gz_servidor"
