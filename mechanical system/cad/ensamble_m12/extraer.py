"""Extrae inventario y caras del conjunto integrado E04 de FreeCAD."""
import argparse
import csv
import hashlib
import json
from collections import defaultdict
from pathlib import Path
import re

import FreeCAD as app
import Part
import numpy as np


def agrupacion(o,p):
    codigo=o.Name.upper()
    if p in {"OrugaI","OrugaD","ApoyoI","ApoyoD"}:
        lado=p[-1]
        if p.startswith("Apoyo"):
            return "apoyos",lado
        freno=codigo.startswith(("FO","ET","FRE"))
        return "orugas","Freno "+lado if freno else "Tracción "+lado
    if p in {"Dedo1","Dedo2","Carga"} or (
            p=="Brida" and codigo.startswith(("PI","SU","PS","TG","FA"))):
        etiqueta="Lastre" if p=="Carga" else ("Mordazas" if p.startswith("Dedo") or codigo.startswith("PI") else "Fijación")
        return "pinza",etiqueta
    ejes={"Giro":"J1","Hombro":"J2","Codo":"J3","Rollo":"J4","Inclinacion":"J5","Brida":"J6"}
    if p in ejes:
        return "brazo",ejes[p]
    if p=="Casco":
        if codigo.startswith(("NV","EQ10","EQ11","EQ09")):
            return "sensores","Soportes y sensores"
        if codigo=="CH06":
            return "termico","Interfaz de gabinete"
        return "casco","Estructura"
    if codigo.startswith(("TH","HS","FV")) or codigo=="U1":
        etiqueta="Conversión" if codigo=="U1" else (
            "Disipador" if codigo.startswith("HS") else ("Ventilación" if codigo.startswith(
                ("FV","TH06","TH07","TH08","TH09","TH10","TH2")) else "Interfaz de gabinete"))
        return "termico",etiqueta
    if codigo.startswith(("NV","EQ10","EQ11","EQ09")):
        return "sensores","Soportes y sensores"
    if codigo.startswith(("CL","BP","BS","BT","BM","EQ01","EQ02","EQ03","FU","KP","RP","FR","F4","K0","K2","QF","X1","X3")):
        sub="Celdas y bandeja" if codigo.startswith(("CL","BP","BS","BT","EQ01")) else "BMS y protecciones"
        return "potencia",sub
    if re.fullmatch("W[0-9]+",codigo):
        return "control","Arnés"
    return "control","Portadora" if codigo.startswith("PC") else "Interfaces y procesadores"


def mundial(o):
    forma=o.Shape.copy()
    forma.Placement=o.getGlobalPlacement()*o.Placement.inverse()*forma.Placement
    return forma


def extraer(cad,salida):
    doc=app.openDocument(str(cad))
    # Usar la pieza de cálculo para la cantidad, el material y la masa.
    # Si existe un STEP comercial asociado se usa su piel para el dibujo.
    oem={o.CuerpoDeCalculo:o for o in doc.Objects if hasattr(o,"CuerpoDeCalculo")}
    faces=defaultdict(list)
    registro=[]
    for o in doc.Objects:
        y=False
        if o.TypeId!="Part::Feature" or not o.InList:
            continue
        if not hasattr(o,"Codigo"):
            if not re.fullmatch(r"W\d{2}",o.Name):
                continue
            y=True
        parent=o.InList[0].Name
        grupo,sub=agrupacion(o,parent)
        forma=mundial(oem.get(o.Name,o))
        if y:
            tubos=[]
            for edge in forma.Edges:
                pts=edge.discretize(Number=max(2,min(16,round(edge.Length/16)+2)))
                for a,b in zip(pts,pts[1:]):
                    v=b-a
                    if v.Length>.1:
                        tubos.append(Part.makeCylinder(1.2,v.Length,a,v))
            forma=Part.makeCompound(tubos)
        if forma.isNull():
            continue
        vertices,tri=forma.tessellate(.9)
        if tri:
            v=np.asarray([list(q) for q in vertices],np.float32)
            tri=np.asarray(tri)
            faces[(grupo,sub)].append(v[tri])
        registro.append(dict(id=getattr(o,"Codigo",o.Name), objeto=o.Name,
            referencia=o.Label, conjunto=grupo, subconjunto=sub,
            material=getattr(o,"MaterialNominal","Ruta de servicio"),proceso=getattr(o,"Proceso","Tendido CAD"),
            masa_kg=getattr(o,"MasaNominalKg",""),representacion="envolvente de cálculo" if o.Name not in oem and not y else (
                "eje del arnés" if y else "superficie de STEP del proveedor")))
    with (salida/"inventario_ensamble_e04.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(registro[0]))
        w.writeheader()
        w.writerows(registro)
    sets={f"{g}__{s}":np.concatenate(tri) for (g,s),tri in faces.items()}
    np.savez_compressed(salida/"geometria_ensamble_e04.npz",**sets)
    with cad.open("rb") as f:
        cad_hash=hashlib.file_digest(f,"sha256").hexdigest()
    (salida/"ensamble_e04.json").write_text(json.dumps({
        "cad_sha256":cad_hash,"componentes_y_rutas":len(registro),"subconjuntos":len(sets),
        "grupos":sorted({g for g,_ in faces}),"triangulos":sum(len(t) for t in sets.values())
    },indent=2)+"\n")
    print(len(registro),len(sets),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("cad",type=Path)
    p.add_argument("salida",type=Path)
    a=p.parse_args()
    a.salida.mkdir(parents=True,exist_ok=True)
    extraer(a.cad.resolve(),a.salida.resolve())
