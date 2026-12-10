#!/usr/bin/env bash
set -euo pipefail
fuente="$1/cruce_movil.cc"
salida="$2/libaether_cruce_movil.so"
if [[ -f "$salida" && ! "$fuente" -nt "$salida" ]]; then exit 0; fi
for pc in /opt/ros/jazzy/opt/*/lib/pkgconfig; do
    export PKG_CONFIG_PATH="$pc${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
done
parcial=$(mktemp "$2/.libaether_cruce_movil.XXXXXX")
trap 'rm -f -- "$parcial"' EXIT
g++ -std=c++17 -O1 -fPIC -shared "$fuente" \
    $(pkg-config --cflags --libs gz-sim8 gz-plugin2-register) -o "$parcial"
mv -f -- "$parcial" "$salida"
