"""Exporta los sólidos y certifica la equivalencia geométrica de las posiciones R07."""
import argparse
from collections import defaultdict
import csv
from hashlib import file_digest
import json
from pathlib import Path


REFERENCIAS = {
    "ELI01": ("EL", 104), "PAI01": ("PA", 104), "PEI01": ("PE", 104),
    "BC04IP1": ("BC04", 6), "ETIS1": ("ETIS", 4), "ETIE": ("ETE", 2),
    "ETIF": ("ETF", 2), "FOIT1": ("FOT", 8), "SU021": ("SU02", 8),
}


def huella(ruta):
    with ruta.open("rb") as archivo:
        return file_digest(archivo, "sha256").hexdigest()


def extraer(salida, destino):
    import FreeCAD as app
    import Part

    cad = salida / "AETHER-R07.FCStd"
    bom = salida / "bom_r07.csv"
    destino.mkdir(parents=True, exist_ok=True)
    with bom.open(newline="", encoding="utf-8") as archivo:
        datos = list(csv.DictReader(archivo))
    planos = salida / "indice_planos_r07.csv"
    with planos.open(newline="", encoding="utf-8") as archivo:
        indice = {fila["id"]: fila for fila in csv.DictReader(archivo)}

    def seleccionar(identificador, pieza):
        codigo = pieza["id"]
        if identificador == "ETIS1":
            return codigo.startswith(("ETIS", "ETDS"))
        if identificador in {"ETIE", "ETIF"}:
            return codigo in {identificador, "ETD"+identificador[-1]}
        if identificador == "FOIT1":
            return codigo.startswith(("FOIT", "FODT"))
        if identificador == "BC04IP1":
            return codigo.startswith(("BC04IP", "BC04DP"))
        return codigo.startswith(REFERENCIAS[identificador][0])

    def firma(forma):
        return dict(volumen_mm3=forma.Volume, superficie_mm2=forma.Area, solidos=len(forma.Solids),
                    aristas=len(forma.Edges), caras=len(forma.Faces))

    doc = app.openDocument(str(cad))
    try:
        modelos = {}
        enlaces = []
        for identificador, (_, cantidad) in REFERENCIAS.items():
            objeto = doc.getObject(identificador)
            s = objeto.Shape.copy()
            base = sum((parte.CenterOfMass*parte.Volume for parte in s.Solids),
                       app.Vector(0,0,0))/s.Volume
            s.translate(-base)
            rep = firma(s)
            assert rep["solidos"] == 1 and s.isValid()
            p = s.BoundBox
            ruta = destino / f"{identificador}.brep"
            s.exportBrep(str(ruta))
            modelos[identificador] = dict(**rep, caja_mm=[[p.XMin,p.YMin,p.ZMin],[p.XMax,p.YMax,p.ZMax]],
                                          origen_centro_objeto_mm=list(base), huella_brep=huella(ruta))
            candidatos = [pieza for pieza in datos if seleccionar(identificador, pieza)]
            assert len(candidatos) == cantidad, (identificador, len(candidatos))
            grupos = defaultdict(set)
            for pieza in candidatos:
                codigo = pieza["id"]
                original = doc.getObject(codigo).Shape
                dato = firma(original)
                if codigo == identificador:
                    equivalente = True
                else:
                    equivalente = (all(abs(dato[key]-rep[key]) <= 1e-6*max(abs(rep[key]),1.) for key in rep)
                                   and pieza["material"] == objeto.MaterialNominal)
                grupos[indice[codigo]["referencia"]].add(codigo)
                enlaces.append(dict(id=codigo, representante=identificador, material=pieza["material"],
                                     grupo=pieza["grupo"], plano=indice[codigo]["hoja"],
                                     referencia_plano=indice[codigo]["referencia"],
                                     invariante_geometrico_equivalente=int(equivalente)))
            modelos[identificador]["referencias_indice"] = sorted(grupos)
    finally:
        app.closeDocument(doc.Name)

    (destino / "geometria_fijaciones_r07.json").write_text(json.dumps(dict(
        revision="AETHER-M07-R07", sha256_cad=huella(cad), sha256_bom=huella(bom), modelos=modelos, enlaces=enlaces
    ), ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    print(f"{len(modelos)} geometrías extraídas, {sum(e['invariante_geometrico_equivalente'] for e in enlaces)} invariantes coincidentes.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida", type=Path)
    parser.add_argument("destino", type=Path)
    args = parser.parse_args()
    extraer(args.salida.resolve(), args.destino.resolve())
