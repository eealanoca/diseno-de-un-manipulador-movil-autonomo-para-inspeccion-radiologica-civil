"""Exporta las secciones estructurales de la revisión cargada en FreeCAD."""

import argparse
from pathlib import Path

from conjunto import app, guardar_json, ROOT
from hashlib import file_digest


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--salida",type=Path,default=ROOT/"build/redisenio")
    p.add_argument("--serie",choices=("R02","R04","R07"),default="R02")
    a=p.parse_args()
    s=a.salida.resolve()
    archivo = s/f"AETHER-{a.serie}.FCStd"
    documento=app.openDocument(str(archivo))
    resultado={}
    codigos = ("AR10", "AR16", "SU03", "CH11") if a.serie == "R07" else ("AR10", "AR16", "SU03")
    for codigo in codigos:
        objeto = documento.getObject(codigo)
        f=objeto.Shape
        b=f.BoundBox
        resultado[codigo]={"min_mm":[b.XMin,b.YMin,b.ZMin],"max_mm":[b.XMax,b.YMax,b.ZMax],
                           "volumen_mm3":f.Volume,"pared_mm":3}
        if a.serie != "R07":
            f.exportStep(str(s/f"{codigo}.step"))
    if a.serie == "R07":
        with archivo.open("rb") as modelo:
            resultado = {"sha256_cad": file_digest(modelo, "sha256").hexdigest(), "secciones": resultado}
    guardar_json(s/f"perfiles_{a.serie.lower()}.json",resultado)
    app.closeDocument(documento.Name)
