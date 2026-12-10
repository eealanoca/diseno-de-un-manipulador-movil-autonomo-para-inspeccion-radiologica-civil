"""Extrae una proyección de las poleas y la correa del CAD original."""

import argparse
from pathlib import Path

from conjunto import app, Part, V, guardar_json
import TechDraw


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    s=p.parse_args().salida.resolve()
    d=app.openDocument(str(s/"AETHER-R03.FCStd"))
    tren=Part.makeCompound([d.getObject(c).Shape for c in ("PI13","PI14","PI15")])
    g=TechDraw.project(tren,V(0,-1,0))
    aristas=[[[v.x,v.y] for v in e.discretize(Deflection=.05)]
             for perfil in g[:2] for e in perfil.Edges]
    guardar_json(s/"proyeccion_correa_r03.json",aristas)
    app.closeDocument(d.Name)
