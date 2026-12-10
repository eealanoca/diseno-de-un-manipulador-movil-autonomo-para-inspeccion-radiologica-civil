"""Deriva dos escenarios de fallo sobre el mundo certificado de origen."""

import argparse
from hashlib import sha256
import json
from os import path
from pathlib import Path
from xml.etree import ElementTree as ET

CASOS = {
    "saturacion": {"perdida_desde_s": None, "saturacion_desde_s": 44.,
                   "saturacion_entrada_Sv_h": 1300.},
    "recuperacion": {"perdida_desde_s": 44., "perdida_hasta_s": 47.4},
}


def copiar_modelo(archivo, destino):
    arbol = ET.parse(archivo)
    for tag, atributo in (("uri", None), ("mesh", "filename")):
        for elemento in arbol.iter(tag):
            ruta = elemento.get(atributo) if atributo else elemento.text
            if ruta is None:
                continue
            relativa = path.relpath((archivo.parent / ruta).resolve(strict=True), destino.parent)
            if atributo:
                elemento.set(atributo, relativa)
            else:
                elemento.text = relativa
    ET.indent(arbol)
    arbol.write(destino, encoding="utf-8", xml_declaration=True)


def preparar(origen, salida, caso, montaje=None):
    origen, salida = origen.resolve(), salida.resolve()
    salida.mkdir(parents=True, exist_ok=True)
    cfg = json.loads((origen/"parametros.json").read_text())
    archivos = {"mundo": origen/cfg["mundo"], "origen_urdf": origen/cfg["origen_urdf"]}
    hash_fisico = sha256(archivos["mundo"].read_bytes()).hexdigest()
    if montaje is not None:
        equivalencia = json.loads((montaje/"equivalencia_m18.json").read_text())
        if (equivalencia["sha256_sdf_fisico_m17"] != hash_fisico or
                not equivalencia["equivalentes_masa_inercia_colisiones_sensores"]):
            raise ValueError("El montaje M18 requiere la misma planta física probada")
        archivos = {"mundo": montaje/"js6300_m18.sdf",
                    "origen_urdf": montaje/"aether_js6300_m18.urdf"}
    for campo in ("mundo", "origen_urdf"):
        cfg[campo] = archivos[campo].name
        copiar_modelo(archivos[campo], salida/cfg[campo])
    cfg["variante"] = caso
    cfg["m18"] = {
        "sha256_sdf_fisico": hash_fisico,
        "sha256_sdf_origen": sha256(archivos["mundo"].read_bytes()).hexdigest(),
        "sha256_sdf_ejecucion": sha256((salida/cfg["mundo"]).read_bytes()).hexdigest(),
        "fuente_intervencion": "Emulador instrumental; OpenMC se conserva.",
    }
    cfg["instrumento"].update(CASOS[caso])
    (salida/"parametros.json").write_text(json.dumps(cfg, ensure_ascii=False, indent=2)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("origen", type=Path)
    parser.add_argument("salida", type=Path)
    parser.add_argument("--caso", required=True, choices=CASOS)
    parser.add_argument("--montaje", type=Path)
    args = parser.parse_args()
    preparar(args.origen, args.salida, args.caso, args.montaje)
