"""Extrae las vistas de revisión desde los sólidos nativos de AETHER R04."""

import argparse
from pathlib import Path

from conjunto import app, guardar_json, vector
from geometria import CONFIG, postura_mesa


def preparar(carpeta, destino, serie, completo=True):
    documento = app.openDocument(str(carpeta/f"AETHER-{serie}.FCStd"))
    piezas = [(o,g) for g in documento.Objects if g.TypeId=="App::Part"
              for o in g.Group if "Codigo" in o.PropertiesList]
    escenas = {}
    escenas["estiba"] = teselar(piezas,.65)
    if serie in ("R05","R06","R07"):
        documento.Parametros.set("B13","1")
        documento.Parametros.set("B14","1")
    for i, angulo in enumerate(postura_mesa(780),2):
        documento.Parametros.set(f"B{i}",str(angulo))
    documento.recompute()
    escenas["agarre"] = teselar(piezas,.65)
    if serie in ("R06","R07"):
        escenas["freno-oruga"] = teselar([(o,g) for o,g in piezas
            if g.Name in ("Casco","Equipos","OrugaI","OrugaD")],.50)
    documento.Parametros.set("B8","130 mm")
    documento.recompute()
    if completo:
        escenas["efector"] = teselar([(o,g) for o,g in piezas
                                     if g.Name in ("Dedo1","Dedo2","Carga")
                                     or (o.Name.startswith(("PI","PS")) and o.Name!="PI19")],.32)
        if serie=="R05":
            escenas["frenos"] = teselar([(o,g) for o,g in piezas if o.Name.startswith(("AF2","AR03","AR07","AR08","AR05"))],.38)
    guardar_json(destino,escenas)
    app.closeDocument(documento.Name)


def teselar(piezas,tolerancia):
    salida = []
    for objeto,grupo in piezas:
        forma = objeto.Shape.copy()
        forma.Placement = grupo.getGlobalPlacement()*forma.Placement
        vertices, caras = forma.tessellate(tolerancia)
        color = [.82,.48,.17] if grupo.Name=="Carga" else list(objeto.ColorCAD[:3])
        salida.append(dict(nombre=objeto.Label,color=color,
                           puntos=[vector(v) for v in vertices],caras=caras))
    return salida


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("mallas",type=Path)
    p.add_argument("--serie",choices=("R04","R05","R06","R07"),default="R04")
    p.add_argument("--solo-conjunto",action="store_true")
    args = p.parse_args()
    preparar(args.salida.resolve(),args.mallas.resolve(),args.serie,not args.solo_conjunto)
