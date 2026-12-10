"""Prepara la misión M26 con la geometría y el campo verificados de M25."""

import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
from shutil import copyfile

from compuerta_mision import leer_programa


def preparar(origen, destino, resumen):
    if destino.exists() or destino.parent.parent != origen.parent.parent:
        raise ValueError("El caso nuevo debe ser hermano del estudio M25 y estar vacío.")
    config = json.loads((origen / "parametros.json").read_text(encoding="utf-8"))
    with (origen / "registro_ros_m17.csv").open(encoding="utf-8", newline="") as archivo:
        llegada = next(f for f in csv.DictReader(archivo) if f["inspeccion_confirmada"] in {"True", "1"})
    datos = dict(resumen_brazo="../brazo/" + resumen.name,
                 sha256_resumen_brazo=sha256(resumen.read_bytes()).hexdigest(),
                 pose_inspeccion_m_rad=[float(llegada[k]) for k in ("x_m", "y_m", "z_m", "yaw_rad")],
                 tolerancia_pose_m=.03, tolerancia_yaw_rad=.04)
    programa = leer_programa(destino, datos, config["periodo_control_s"])
    config["horizonte_s"] += programa
    config["manipulacion_m26"] = datos
    destino.mkdir(parents=True)
    for clave in ("mundo", "origen_urdf"):
        copyfile(origen / config[clave], destino / config[clave])
    (destino / "parametros.json").write_text(
        json.dumps(config, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("origen", type=Path)
    parser.add_argument("destino", type=Path)
    opciones = parser.parse_args()
    origen, destino = opciones.origen.resolve(), opciones.destino.resolve()
    preparar(origen, destino, destino.parent / "brazo" / "resumen_brazo.json")
