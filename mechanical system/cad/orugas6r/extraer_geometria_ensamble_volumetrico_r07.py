"""Exporta cotas, volumen y orientación local de los siete perfiles del bastidor R07."""

import argparse
from hashlib import file_digest
import json
from pathlib import Path

import FreeCAD as app

PERFILES = (("CH10",1,3), ("CH11",1,3), ("CH121",2,2), ("CH122",2,2),
            ("SU03",2,3), ("AR10",0,3), ("AR16",0,3))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cad", type=Path)
    parser.add_argument("destino", type=Path)
    args = parser.parse_args()
    doc = app.openDocument(str(args.cad.resolve()))
    cotas = {}
    for codigo, eje, pared in PERFILES:
        perfil = doc.getObject(codigo)
        forma = perfil.Shape
        b = forma.BoundBox
        cotas[codigo] = dict(eje=eje, pared_mm=pared, min_mm=[b.XMin,b.YMin,b.ZMin],
                            max_mm=[b.XMax,b.YMax,b.ZMax], volumen_mm3=forma.Volume)
    app.closeDocument(doc.Name)
    with args.cad.open("rb") as f:
        huella = file_digest(f,"sha256").hexdigest()
    args.destino.parent.mkdir(parents=True,exist_ok=True)
    args.destino.write_text(json.dumps(dict(sha256_cad=huella,secciones=cotas),indent=2)+"\n",
                            encoding="utf-8")


if __name__=="__main__":
    main()
