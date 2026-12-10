"""Construye los cruces laterales del JS6300 sobre la planta M18."""

import argparse
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path
import sys
from xml.etree import ElementTree as ET


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m20"))
from preparar import (
    FALLOS_INSTRUMENTALES, caja_sdf, cara_este, crear_caja,
    limites, muro_laberinto, radio_base, recursos_relativos,
)


PERFILES = {
    "cruce_cercano": (5.22, 1.35, 4.95, 1.29),
    "cruce_anticipado": (6.18, .55, 5.70, 1.14),
}
DIMENSIONES_M = (.38, .42, .60)
X_INICIAL_M = .21
OBSTACULO = "m23_obstaculo_cruce"


def preparar(origen, destino, caso, horizonte, *, preferencias_retorno=False):
    destino.mkdir(parents=True, exist_ok=True)
    cfg = json.loads((origen / "parametros.json").read_text(encoding="utf-8"))
    sdf, urdf = origen / cfg["mundo"], origen / cfg["origen_urdf"]
    huella_origen = sha256(sdf.read_bytes()).hexdigest()
    if huella_origen != cfg.get("m18", {}).get("sha256_sdf_ejecucion"):
        raise ValueError("El SDF base no coincide con la planta M18 registrada.")
    arbol, robot = ET.parse(sdf), ET.parse(urdf)
    mundo = arbol.find("world")
    mundo.set("name", "js6300_m23")
    pared = mundo.find("model[@name='muro_oeste']")
    piso = mundo.find("model[@name='losa_1']")
    _, max_pared = caja_sdf(pared, pared.find("link/collision"))
    min_piso, max_piso = caja_sdf(piso, piso.find("link/collision"))
    y, t_inicio, t_final, x_final = PERFILES[caso]
    z = max_piso[2] + DIMENSIONES_M[2] / 2
    inicio, fin = (X_INICIAL_M, y, z), (x_final, y, z)
    min_paso = limites(inicio, DIMENSIONES_M)[0]
    max_paso = limites(fin, DIMENSIONES_M)[1]
    aristas = muro_laberinto(mundo, origen)
    borde_este = min(cara_este(aristas, yy) for yy in (min_paso[1], y, max_paso[1]))
    if not (min_paso[0] >= max_pared[0] and max_paso[0] <= borde_este and
            all(min_piso[eje] <= min_paso[eje] < max_paso[eje] <= max_piso[eje] for eje in (0, 1))):
        raise ValueError("El recorrido del obstáculo debe caber entre los muros y sobre la losa.")
    crear_caja(mundo, OBSTACULO, inicio, DIMENSIONES_M, ".79 .31 .15 1")
    modelo = mundo.find(f"model[@name='{OBSTACULO}']")
    plugin = ET.SubElement(modelo, "plugin", filename="libaether_cruce_movil.so", name="aether::CruceMovil")
    for campo, valor in (
        ("inicio_m", " ".join(map(str, inicio))), ("fin_m", " ".join(map(str, fin))),
        ("t_inicio_s", str(t_inicio)), ("t_final_s", str(t_final)),
    ):
        ET.SubElement(plugin, campo).text = valor

    recursos_relativos(arbol, sdf, destino)
    recursos_relativos(robot, urdf, destino)
    for campo in FALLOS_INSTRUMENTALES:
        cfg["instrumento"].pop(campo, None)
    cfg.update(variante=caso, horizonte_s=horizonte, mundo="js6300_m23.sdf", origen_urdf="aether_js6300_m23.urdf")
    for xml, nombre in ((arbol, cfg["mundo"]), (robot, cfg["origen_urdf"])):
        ET.indent(xml)
        xml.write(destino / nombre, encoding="utf-8", xml_declaration=True)
    radio, ancho = radio_base(mundo)
    cfg["m20"] = {
        "caso": caso, "sha256_sdf_m18": huella_origen,
        "sha256_sdf_ejecucion": sha256((destino / cfg["mundo"]).read_bytes()).hexdigest(),
        "radio_circunscrito_base_m": radio, "ancho_base_m": ancho, "obstaculos": [],
    }
    cfg["m23"] = {
        "corredor_x_m": [max_pared[0], borde_este],
        "cruce": {
            "id": OBSTACULO, "dimensiones_m": DIMENSIONES_M, "x_inicial_m": X_INICIAL_M,
            "x_final_m": x_final, "y_m": y, "z_m": z, "t_inicio_s": t_inicio, "t_final_s": t_final,
            "velocidad_x_m_s": (x_final - X_INICIAL_M) / (t_final - t_inicio),
            "fuente_verdad": "obstaculo_gazebo.csv",
        },
    }
    if preferencias_retorno:
        cfg["m23"]["preferencias_retorno"] = True
    (destino / "parametros.json").write_text(
        json.dumps(cfg, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("origen", type=Path)
    cli.add_argument("destino", type=Path)
    cli.add_argument("--caso", choices=PERFILES, action="append")
    cli.add_argument("--horizonte", type=float, default=18.)
    cli.add_argument("--preferencias-retorno", action="store_true", help="Evalúa maniobras también durante la vuelta.")
    args = cli.parse_args()
    if not isfinite(args.horizonte) or args.horizonte < 6.:
        cli.error("El horizonte debe ser de al menos 6 s.")
    for caso in args.caso or PERFILES:
        preparar(args.origen.resolve(), args.destino.resolve() / caso, caso, args.horizonte,
                 preferencias_retorno=args.preferencias_retorno)


if __name__ == "__main__":
    main()
