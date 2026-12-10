"""Extrae piezas STEP y datos de sus caras desde el documento FreeCAD R07."""

import argparse
from hashlib import file_digest
import json
from pathlib import Path

import FreeCAD as app


def punto(v):
    return [float(v.x),float(v.y),float(v.z)]


def caja(b):
    return [[b.XMin,b.YMin,b.ZMin],[b.XMax,b.YMax,b.ZMax]]


def exportar(archivo,salida,codigos):
    salida.mkdir(parents=True,exist_ok=True)
    documento=app.openDocument(str(archivo))
    registro={}
    try:
        for codigo in codigos:
            obj=documento.getObject(codigo)
            f=obj.Shape
            if f.isNull() or not f.isValid():
                raise ValueError(f"Geometría nativa inválida de {codigo}")
            ruta=salida/f"{codigo}.step"
            f.exportStep(str(ruta))
            caras=[]
            for i,cara in enumerate(f.Faces,1):
                s=cara.Surface
                caras.append(dict(id=i,tipo=type(s).__name__,centro_mm=punto(cara.CenterOfMass),
                                  caja_mm=caja(cara.BoundBox),area_mm2=cara.Area,
                                  radio_mm=getattr(s,"Radius",None),
                                  eje=punto(s.Axis) if hasattr(s,"Axis") else None,
                                  centro_superficie_mm=punto(s.Center) if hasattr(s,"Center") else None))
            with ruta.open("rb") as stream:
                sha=file_digest(stream,"sha256").hexdigest()
            centro = [sum(punto(s.CenterOfMass)[j]*s.Volume for s in f.Solids)/f.Volume for j in range(3)]
            registro[codigo]=dict(titulo=str(obj.Label),material=str(obj.MaterialNominal),
                                  caja_mm=caja(f.BoundBox),centro_mm=centro,
                                  volumen_mm3=f.Volume,n_solidos=len(f.Solids),
                                  caras=caras,sha256_step=sha)
    finally:
        app.closeDocument(documento.Name)
    with archivo.open("rb") as stream:
        origen=file_digest(stream,"sha256").hexdigest()
    (salida/"geometria_brazo_3d_r07.json").write_text(
        json.dumps(dict(sha256_cad=origen,piezas=registro),ensure_ascii=False,indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("archivo",type=Path)
    p.add_argument("salida",type=Path)
    p.add_argument("--piezas",nargs="+",default=["AR032","AR08","AR14","AR13","PI071","PI072","PI01"])
    a=p.parse_args()
    exportar(a.archivo.resolve(),a.salida.resolve(),a.piezas)
