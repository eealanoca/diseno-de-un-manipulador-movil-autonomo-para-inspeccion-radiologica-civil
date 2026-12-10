"""Prepara el JS6300 para el banco integrado con el brazo en línea."""

from argparse import ArgumentParser
import json
from pathlib import Path
from shutil import copyfile
from xml.etree import ElementTree as ET


BASE = Path(__file__).resolve().parents[2]
ESTUDIO = BASE / "estudios" / "js6300_m26"


def preparar(destino, modo):
    origen = ESTUDIO / "cruce_cercano"
    anterior = ESTUDIO / "brazo"
    config = json.loads((origen / "parametros.json").read_text(encoding="utf-8"))
    nominal = config.pop("manipulacion_m26")
    pose = nominal["pose_inspeccion_m_rad"]
    config["control_integrado"] = {"pose_estacion": pose, "maximo_brazo_s": 34.,
                                  "alcance_recorrido": modo}
    brazo = destino / "brazo_en_linea"
    destino.mkdir(parents=True)
    brazo.mkdir()
    for nombre in ("aether_brazo_m26.urdf", "escena.json"):
        copyfile(anterior / nombre, brazo / nombre)
    copyfile(origen / config["origen_urdf"], destino / config["origen_urdf"])
    mundo = ET.parse(origen / config["mundo"])
    if modo == "estacion":
        # Piloto corto: posición de inspección del registro y primer hito del regreso previo.
        modelo = mundo.find("./world/model[@name='aether']/pose")
        modelo.text = " ".join(str(x) for x in (pose[0], pose[1], pose[2], 0., 0., pose[3]))
        config["pose_inicial"] = [pose[0], pose[1], pose[3]]
        config["puntos"] = config["puntos"][-2:]
        config["horizonte_s"] = 55.
    else:
        config["horizonte_s"] += config["control_integrado"]["maximo_brazo_s"]
    ET.indent(mundo)
    mundo.write(destino / config["mundo"], encoding="utf-8", xml_declaration=True)
    (destino / "parametros.json").write_text(
        json.dumps(config, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("destino", type=Path)
    cli.add_argument("--recorrido", choices=("estacion", "completo"), default="estacion")
    args = cli.parse_args()
    preparar(args.destino.resolve(), args.recorrido)


if __name__ == "__main__":
    main()
