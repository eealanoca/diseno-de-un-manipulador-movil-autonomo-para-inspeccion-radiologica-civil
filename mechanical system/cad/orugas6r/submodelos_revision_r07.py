"""Campos de los asientos de retención, travesaño y acoplamiento de la pinza R07."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from cad.orugas6r.piezas_solidas_r07 import retencion, simular, tomar_torsores


SECCION=("R7ADA","R7ADB","R7AIA","R7AIB","PI09","AB6R")


def compresion(salida):
    critico=(None,0.,0.)
    for ruta in sorted((salida/"simulaciones_criticas/impacto").glob("impacto_*_r07.csv")):
        d=np.genfromtxt(ruta,delimiter=",",names=True,usecols=("t_s","asiento_N"))
        i=int(np.argmax(d["asiento_N"]))
        if d["asiento_N"][i]>critico[2]:
            critico=(ruta.name.removeprefix("impacto_").removesuffix("_r07.csv"),float(d["t_s"][i]),float(d["asiento_N"][i]))
    return critico


def condiciones(salida,codigo,p,asiento):
    x,y,z=p.T
    if codigo.startswith("R7A"):
        caso,t,F=asiento
        bajo=np.flatnonzero(abs(x-x.min())<.01)
        alto=np.flatnonzero(abs(x-x.max())<.01)
        centro=p[alto].mean(axis=0)
        return bajo,alto,[-F/4,0,0],np.zeros(3),dict(caso=caso,t_s=t),centro,\
            "Cuarta parte de la compresión simultánea del asiento en cara plana, con la cara posterior apoyada."
    if codigo=="PI09":
        F,M,caso=retencion(salida,"apoyo_guia")
        fijo=np.flatnonzero((abs(y)<14.9)&(z<18.04)&(x<41.1))
        alto=np.flatnonzero((abs(y)>76)&(z<18.07))
        return fijo,alto,np.array([F[0],0,F[2]]),[0,0,0],caso,[48.5,0.,18.],\
            "Carga radial de las guías distribuida en dos áreas de contacto del travesaño."
    F,M,caso=tomar_torsores(salida,6,"fuerza")
    bajo=np.flatnonzero((x<-3.95)&(np.hypot(y,z)>10))
    alto=np.flatnonzero((x>-.05)&(np.hypot(y,z)<19))
    return bajo,alto,F,M,caso,[0,0,0],"Torsor de J6 entre la cara de salida del motor y la brida."


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--gmsh",default="gmsh")
    a=p.parse_args()
    base=a.salida/"volumen3d/revision"
    destino=base/"piezas"
    fichas=json.loads((base/"cad/geometria_brazo_3d_r07.json").read_text())
    asiento=compresion(a.salida)
    campos={}
    for codigo in SECCION:
        h=9. if codigo=="PI09" else 4. if codigo=="AB6R" else 2.5
        campos[codigo]=simular(a.salida,destino,codigo,base/"cad"/f"{codigo}.brep",fichas["piezas"][codigo],h,
                               lambda s,k,p: condiciones(s,k,p,asiento),a.gmsh)
        print(codigo,campos[codigo]["sigma_max_MPa"],flush=True)
        (destino/"resumen.json").write_text(json.dumps(dict(sha256_cad=fichas["sha256_cad"],piezas=campos),indent=2)+"\n")


if __name__=="__main__":
    main()
