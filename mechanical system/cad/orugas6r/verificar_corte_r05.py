"""Revisa en CAD las poses de mayor descenso previstas en el corte."""

import argparse
import csv
import json
from math import degrees
from pathlib import Path
from itertools import combinations

from conjunto import app, guardar_json
from verificar import interferencias, mesas_en_base


def verificar(salida):
    documento=app.openDocument(str(salida/"AETHER-R05.FCStd"))
    objetos={o.Name:(o,g) for g in documento.Objects if g.TypeId=="App::Part"
             for o in g.Group if "Codigo" in o.PropertiesList}
    moviles={"Giro","Hombro","Codo","Rollo","Inclinacion","Brida","Dedo1","Dedo2","Carga"}
    externas=mesas_en_base()

    def globales():
        formas={}
        for nombre,(objeto,grupo) in objetos.items():
            f=objeto.Shape.copy()
            f.Placement=grupo.getGlobalPlacement()*f.Placement
            formas[nombre]=f
        return formas

    pares=[(a,b) for a,b in combinations(objetos,2)
           if objetos[a][1].Name!=objetos[b][1].Name
           and (objetos[a][1].Name in moviles or objetos[b][1].Name in moviles)]
    brazo=[a for a,(_,g) in objetos.items() if g.Name in moviles]
    resultados=[]
    casos=json.loads((salida/"corte_r05.json").read_text())["casos"]
    for caso in casos:
        id_=caso["caso"]
        documento.Parametros.set("B13","0" if id_=="estiba_en_pendiente_freno_preaplicado" else "1")
        documento.Parametros.set("B14","0" if id_=="estiba_en_pendiente_freno_preaplicado" else "1")
        with (salida/f"corte_{id_}_r05.csv").open(newline="") as f:
            filas=list(csv.DictReader(f))
        baja=min(filas,key=lambda fila:float(fila["cota_inferior_m"]))
        for i in range(1,7):
            documento.Parametros.set(f"B{i+1}",str(degrees(float(baja[f"q{i}_rad"]))))
        documento.recompute()
        formas=globales()
        choque=interferencias(formas,pares)
        choque_mesa=[]
        if id_ not in ("estiba_en_pendiente_freno_preaplicado","corte_orientacion"):
            choque_mesa=interferencias(formas|externas,((k,mesa) for k in brazo for mesa in externas))
        resultados.append(dict(caso=id_,t_s=float(baja["t_s"]),
                               interferencias_robot=choque,interferencias_mesa=choque_mesa))
    app.closeDocument(documento.Name)
    guardar_json(salida/"geometria_corte_r05.json",resultados)
    print([(r["caso"],len(r["interferencias_robot"]),len(r["interferencias_mesa"]))
           for r in resultados],flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    verificar(p.parse_args().salida.resolve())
