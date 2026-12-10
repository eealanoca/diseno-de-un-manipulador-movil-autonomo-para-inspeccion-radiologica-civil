"""Extrae masa, centro e inercia por posición del CAD R07."""
import argparse
import csv
from hashlib import file_digest
import json
import os
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
CUERPOS_BASE = {"Casco", "Equipos", "OrugaI", "OrugaD", "ApoyoI", "ApoyoD"}


def huella(ruta):
    with ruta.open("rb") as archivo:
        return file_digest(archivo, "sha256").hexdigest()


def leer_json(ruta):
    return json.loads(ruta.read_text(encoding="utf-8"))


def extraer(salida, destino):
    os.environ["AETHER_CONFIG_CAD"] = str(salida / "configuracion_cad.json")
    from cad.orugas6r.conjunto import Fila, app, masa_inercia

    cad = salida / "AETHER-R07.FCStd"
    bom = salida / "bom_r07.csv"
    verificacion = leer_json(salida / "verificacion_r07.json")
    huella_cad = huella(cad)
    if huella_cad != verificacion["sha256_cad"]:
        raise ValueError("El CAD de entrada no coincide con la verificación de R07.")
    with bom.open(encoding="utf-8", newline="") as ruta:
        filas = list(csv.DictReader(ruta))
    with (salida / "indice_planos_r07.csv").open(encoding="utf-8", newline="") as ruta:
        hojas = {f["id"]: f["hoja"] for f in csv.DictReader(ruta)}

    def cuerpo(grupo):
        if grupo in CUERPOS_BASE:
            return "Base"
        if grupo in {"Dedo1", "Dedo2"}:
            return "Brida"
        return grupo

    doc = app.openDocument(str(cad))
    try:
        marcos = {nombre: doc.getObject(nombre) for nombre in
                  ({f["grupo"] for f in filas} | {"Base", "Brida"})}

        def transformar(grupo):
            return marcos[cuerpo(grupo)].getGlobalPlacement().inverse() * marcos[grupo].getGlobalPlacement()

        def propiedades(fila, objeto):
            forma = objeto.Shape.copy()
            forma.Placement = transformar(fila["grupo"]) * forma.Placement
            ficha = Fila(fila["grupo"], objeto, fila["familia"], float(objeto.MasaNominalKg) or None, False)
            masa, com, inercia = masa_inercia(forma, ficha)
            if abs(masa-float(fila["masa_kg"])) > 5.1e-8:
                raise ValueError(f"{fila['id']}: la masa del CAD difiere de la masa de su BOM.")
            return dict(masa_kg=masa, centro_m=com, inercia_kg_m2=inercia, solidos=len(forma.Solids))

        posiciones = []
        for fila in filas:
            objeto = doc.getObject(fila["id"])
            if objeto.Codigo != fila["id"]:
                raise ValueError(f"{fila['id']}: identificador CAD incoherente.")
            dat = propiedades(fila, objeto)
            posiciones.append(dict(id=fila["id"], componente=fila["componente"], grupo=fila["grupo"],
                                   familia=fila["familia"], cuerpo=cuerpo(fila["grupo"]),
                                   material=fila["material"], plano=hojas[fila["id"]], **dat))
        celda = doc.Parametros.getCellFromAlias("ApoyosDesplegados")
        doc.Parametros.set(celda, "1")
        doc.recompute()
        for pieza, fila in zip(posiciones, filas):
            if pieza["grupo"] in {"ApoyoI", "ApoyoD"}:
                dat = propiedades(fila, doc.getObject(pieza["id"]))
                pieza["mesa"] = {k: dat[k] for k in ("centro_m", "inercia_kg_m2")}
    finally:
        app.closeDocument(doc.Name)

    if len(posiciones) != len({p["id"] for p in posiciones}):
        raise ValueError("La BOM contiene identificadores repetidos.")
    destino.parent.mkdir(parents=True, exist_ok=True)
    datos = dict(revision="AETHER-M07-R07", sha256_cad=huella_cad, sha256_bom=huella(bom),
                 posiciones=posiciones)
    destino.write_text(json.dumps(datos, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")
    print(f"{len(posiciones)} posiciones extraídas. Peso en CAD: {sum(p['masa_kg'] for p in posiciones):.12g} kg.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida", type=Path)
    parser.add_argument("destino", type=Path)
    args = parser.parse_args()
    extraer(args.salida.resolve(), args.destino.resolve())
