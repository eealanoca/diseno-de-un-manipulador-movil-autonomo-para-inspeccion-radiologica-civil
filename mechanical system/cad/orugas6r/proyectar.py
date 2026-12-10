"""Proyección ortográfica del sólido de oruga para la lámina de tracción."""

import argparse
from pathlib import Path

from conjunto import Part, ROOT, V, construir, guardar_json
import TechDraw


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--salida",type=Path,default=ROOT/"build/redisenio")
    destino=p.parse_args().salida.resolve()
    m,_=construir()
    formas=m.formas(lambda fila:fila.grupo=="OrugaI" and not fila.retirable)
    grupo=TechDraw.project(Part.makeCompound(list(formas.values())),V(0,-1,0))
    aristas=[[[q.x,q.y] for q in e.discretize(Deflection=.16)]
             for trazos in grupo[:2] for e in trazos.Edges]
    guardar_json(destino/"proyeccion_oruga.json",aristas)
