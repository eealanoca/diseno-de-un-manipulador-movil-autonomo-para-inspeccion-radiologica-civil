"""Campos nodales e integración de superficies de mallas CalculiX R07."""

import argparse
import json
from pathlib import Path
import re
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))
from cad.fase7.fem import von_mises
from cad.orugas6r.solidos_criticos_r07 import ejecutar_ccx, guardar_json


HEXA_CARAS = ((0,1,2,3,8,9,10,11),(4,5,6,7,12,13,14,15),(0,1,5,4,8,17,12,16),
              (1,2,6,5,9,18,13,17),(2,3,7,6,10,19,14,18),(0,3,7,4,11,19,15,16))
TETRA_CARAS = ((0,1,2,4,5,6),(0,1,3,4,8,7),(0,2,3,6,9,7),(1,2,3,5,9,8))
TIPOS = {"C3D20R":(20,4,HEXA_CARAS),"C3D10":(10,3,TETRA_CARAS)}


def malla_inp(ruta):
    """Lee coordenadas y conectividades sólidas, conservando los identificadores."""
    nodos, elems, superficies, grupo = {}, {}, [], None
    con=[]
    separados={}
    for linea in ruta.read_text().splitlines():
        l=linea.strip()
        if not l or l.startswith("**"):
            continue
        if l.startswith("*"):
            may=l.upper()
            if may=="*NODE":
                grupo="n"
            elif may.startswith("*ELEMENT"):
                tipo=re.search(r"TYPE\s*=\s*(\w+)",may).group(1)
                if tipo in TIPOS:
                    grupo="e"
                    ancho=TIPOS[tipo][0]
                elif tipo=="CPS6":
                    grupo="s"
                else:
                    grupo=None
                con=[]
            else:
                grupo=None
            continue
        if grupo=="n":
            n,*p = l.split(",")
            nodos[int(n)]=list(map(float,p))
        elif grupo=="s":
            n,*p = l.split(",")
            superficies.append(list(map(int,p)))
        elif grupo=="e":
            con.extend(int(x) for x in l.split(",") if x.strip())
            if len(con)==ancho+1:
                elems[con[0]]=con[1:]
                separados[con[0]]=tipo
                con=[]
    if not elems or len(set(separados.values()))!=1:
        raise ValueError(f"Tipo de elemento sólido mixto o sin reconocer: {ruta}")
    return nodos,elems,next(iter(separados.values())),superficies


def resultados_campo(ruta):
    u,s={},{}
    grupo=None
    for l in ruta.read_text().splitlines():
        if " for set " in l and " and time " in l:
            if "displacements" in l and "MAPA" in l:
                grupo="u"
            elif "stresses" in l:
                grupo="s"
            else:
                grupo=None
        elif grupo:
            t=l.split()
            if len(t)==4 and grupo=="u" and t[0].isdigit():
                u[int(t[0])]=list(map(float,t[1:]))
            elif len(t)==8 and grupo=="s" and t[0].isdigit():
                e=int(t[0])
                s[e]=max(s.get(e,0.0),von_mises(list(map(float,t[2:]))))
    return u,s


def calcular_campo(entrada,salida,ccx):
    """Repite una simulación estática con desplazamiento de todos los nodos."""
    salida.mkdir(parents=True,exist_ok=True)
    nodos,elems,tipo,_=malla_inp(entrada)
    txt=entrada.read_text().splitlines()
    primera=next(i for i,l in enumerate(txt) if l.lstrip().upper().startswith("*STEP"))
    n=sorted(nodos)
    conjunto=["*NSET,NSET=MAPA",*(",".join(map(str,n[i:i+12])) for i in range(0,len(n),12))]
    nuevo=txt[:primera]+conjunto+txt[primera:]
    fin=next(i for i,l in enumerate(nuevo) if l.lstrip().upper().startswith("*END STEP"))
    nuevo[fin:fin]=["*NODE PRINT,NSET=MAPA","U"]
    (salida/"caso.inp").write_text("\n".join(nuevo)+"\n",encoding="utf-8")
    ejecutar_ccx(ccx,salida)
    u,s=resultados_campo(salida/"caso.dat")
    faltan_n=set(nodos)-set(u)
    if faltan_n or set(elems)!=set(s):
        raise ValueError(f"Campo incompleto: {len(faltan_n)} nodos y {len(set(elems)-set(s))} elementos")
    return exportar_campo(salida,nodos,elems,tipo,u,s)


def exportar_campo(salida,nodos,elems,tipo,u,s):
    # Cada cara interna comparte todos sus vértices con otra celda y se elimina.
    _,aristas,caras=TIPOS[tipo]
    exterior={}
    for e,el in elems.items():
        for c in caras:
            face=tuple(el[i] for i in c)
            k=tuple(sorted(face[:aristas]))
            if k in exterior:
                exterior.pop(k)
            else:
                exterior[k]=(face,e)
    puntos, desplazamiento, tensiones = [], [], []
    for f,e in exterior.values():
        p=np.array([nodos[i] for i in f])
        v=np.array([u[i] for i in f])
        if aristas==3:
            triangulos=((0,3,5),(3,1,4),(5,4,2),(3,4,5))
        else:
            pp=-p[:4].sum(axis=0)/4+p[4:].sum(axis=0)/2
            vv=-v[:4].sum(axis=0)/4+v[4:].sum(axis=0)/2
            p=np.vstack((p,pp))
            v=np.vstack((v,vv))
            indices=(0,4,1,5,2,6,3,7)
            triangulos=[(a,b,8) for a,b in zip(indices,indices[1:]+indices[:1])]
        for t in triangulos:
            sel=list(t)
            puntos.append(p[sel])
            desplazamiento.append(v[sel])
            tensiones.append(s[e])
    xyz=np.array(list(nodos.values()))
    el_idx=sorted(elems)
    id_n=sorted(nodos)
    np.savez_compressed(salida/"campo_3d.npz",tipo=tipo,
        nodos=xyz,nodo_id=list(nodos),elemento_id=el_idx,
        elem=np.array([elems[i] for i in el_idx]),
        u_n=np.array([u[i] for i in nodos]),sigma_e=np.array([s[i] for i in el_idx]),
        triangulos=np.array(puntos),u_triangulos=np.array(desplazamiento),
        vm_triangulos=np.array(tensiones))
    return dict(nodos=len(nodos),elementos=len(elems),tipo_elemento=tipo,triangulos=len(puntos),
                sigma_max_MPa=max(s.values()),sigma_superficie_MPa=max(tensiones),
                u_max_mm=max(float(np.linalg.norm(d)) for d in u.values()),
                dimensiones_mm=np.ptp(xyz,axis=0).tolist())


def replicar(origen,salida,ccx):
    grupos={}
    origen=origen/"simulaciones_criticas"
    for tipo in ("solidos","guias"):
        resumen = json.loads((origen/tipo/f"resumen_{tipo}_r07.json").read_text())
        piezas=resumen["perfiles" if tipo=="solidos" else "guias"]
        for codigo,casos in piezas.items():
            por_caso={}
            for clase in ("estatica","impacto"):
                caso=casos[clase]
                fina=caso["mallas"][-1]
                entrada=origen/tipo/codigo/clase/f"h_{fina['h_mm']:g}"/"caso.inp"
                destino=salida/codigo/clase
                r=calcular_campo(entrada,destino,ccx)
                np.testing.assert_allclose(r["sigma_max_MPa"],fina["sigma_max_MPa"],rtol=1e-9,atol=1e-8)
                por_caso[clase]=dict(**r,caso=caso["caso"],t_s=caso["t_s"],q_rad=caso["q_rad"],
                    fuerza_N=caso.get("F_N"),momento_Nm=caso.get("M_Nm"),
                    F1_xz_N=caso.get("F1_xz_N"),F2_xz_N=caso.get("F2_xz_N"),
                    equilibrio_N=fina["equilibrio_N"],equilibrio_Nm=fina["equilibrio_Nm"],
                    apoyo="dos secciones con apoyo radial" if tipo=="guias" else (
                          "dos secciones extremas empotradas" if codigo=="CH11" else "empotramiento de sección proximal"),
                    campo=f"{codigo}/{clase}/campo_3d.npz",mapa=f"{codigo}/{clase}/mapa_3d.png",
                    modelo="malla sólida paramétrica reproducida")
                print(codigo,clase,r["sigma_max_MPa"],r["u_max_mm"],flush=True)
            grupos[codigo]=por_caso
    guardar_json(salida/"perfiles_guias_3d_r07.json",
                 dict(sha256_cad=resumen["sha256_cad"],piezas=grupos))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("origen",type=Path)
    p.add_argument("salida",type=Path)
    p.add_argument("--ccx",type=Path,required=True)
    a=p.parse_args()
    replicar(a.origen.resolve(),a.salida.resolve(),a.ccx.resolve())
