"""Comprueba la trayectoria de mesa o el ciclo espacial en el CAD guardado."""

import argparse
import csv
from itertools import combinations
from math import degrees
from pathlib import Path

from conjunto import app, guardar_json, V
from verificar import interferencias, mesas_en_base


def verificar(salida,paso,caso,serie="R03"):
    if paso < 1:
        raise ValueError("El intervalo entre muestras debe ser positivo")
    documento=app.openDocument(str(salida/f"AETHER-{serie}.FCStd"))
    if serie in ("R05","R06","R07"):
        documento.Parametros.set("B13","1")
        documento.Parametros.set("B14","1")
        documento.recompute()
    grupos={"Giro","Hombro","Codo","Rollo","Inclinacion","Brida","Dedo1","Dedo2","Carga"}
    piezas={}
    for grupo in (o for o in documento.Objects if o.TypeId=="App::Part"):
        for hijo in grupo.Group:
            if "Codigo" in hijo.PropertiesList:
                piezas[hijo.Name]=(hijo,grupo)
    moviles={k for k,(o,g) in piezas.items() if g.Name in grupos}

    def transformar(o,g):
        forma=o.Shape.copy()
        forma.Placement=g.getGlobalPlacement()*forma.Placement
        return forma

    base={k:transformar(*p) for k,p in piezas.items() if k not in moviles}
    pares=[(a,b) for a,b in combinations(piezas,2)
           if (a in moviles or b in moviles) and piezas[a][1]!=piezas[b][1]]
    faltas=[]
    error=0.
    minimo_piso=float("inf")
    mesas=mesas_en_base() if caso=="mesa" else {}
    prefijo="trayectoria" if caso=="mesa" else "orientacion"
    archivo=f"{prefijo}_{serie.lower()}.csv"
    with (salida/archivo).open(newline="",encoding="utf-8") as f:
        filas=list(csv.DictReader(f))
        elegidas=sorted(set(range(0,len(filas),paso))|{len(filas)-1})
        for i in elegidas:
            fila=filas[i]
            for j in range(1,7):
                documento.Parametros.set(f"B{j+1}",str(degrees(float(fila[f"q{j}_rad"]))))
            documento.recompute()
            arm={k:transformar(*piezas[k]) for k in moviles}
            cruces=interferencias(base|arm,pares)
            for id_,mesa in mesas.items():
                externos=interferencias(arm|{id_:mesa},((k,id_) for k in arm))
                cruces.extend(externos)
            destino=V(*(1e3*float(fila[f"tcp_{e}_m"]) for e in "xyz"))
            error=max(error,(documento.Carga.getGlobalPlacement().Base-destino).Length)
            minimo_piso=min(minimo_piso,*(f.BoundBox.ZMin for f in arm.values()))
            if cruces:
                faltas.append({"fila":i,"cruces":cruces})
    resultado={"muestras":len(elegidas),"muestras_totales":len(filas),"error_TCP_mm":error,"minimo_z_mm":minimo_piso,"interferencias":faltas}
    resultado["escenarios"]=list(mesas)
    guardar_json(salida/f"verificacion_{caso}_{serie.lower()}.json",resultado)
    app.closeDocument(documento.Name)
    print(len(elegidas),"poses geométricas",len(faltas),"con interferencia",flush=True)
    if faltas or error>1e-5 or minimo_piso<-1e-6:
        raise ValueError(f"La trayectoria de {caso} requiere una corrección")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--paso",type=int,default=6)
    p.add_argument("--caso",choices=["mesa","orientacion"],default="orientacion")
    p.add_argument("--serie",choices=["R03","R04","R05","R06","R07"],default="R03")
    a=p.parse_args()
    verificar(a.salida.resolve(),a.paso,a.caso,a.serie)
