"""Estática de siete sólidos del camino principal de carga del CAD R07."""

import argparse
import json
import os
from pathlib import Path
import sys

import numpy as np
from scipy.sparse import block_diag,csr_matrix
from scipy.sparse.linalg import spsolve

sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from cad.orugas6r.elasticidad_3d_r07 import Solido, prisma, extremos, torsor, guardar_campo
from cad.orugas6r.montaje_j5_3d_r07 import operador

CODIGOS=("CH10","CH11","CH121","CH122","SU03","AR10","AR16")
ALIAS={"AR10":"Hombro","AR16":"Codo"}


def leer(ruta):
    return json.loads(ruta.read_text(encoding="utf-8"))


def recorte(s, eje, c, dist):
    p=s.puntos
    marca=abs(p[:,eje]-c[eje])<.016
    for d,alcance in enumerate(dist):
        if d!=eje:
            marca &= abs(p[:,d]-c[d])<alcance
    return np.flatnonzero(marca)


def preparar(dominio,h):
    origen=leer(dominio/"geometria_cad.json")
    elementos={}
    for codigo in CODIGOS:
        paso=h*(.68 if codigo.startswith("CH12") else .84 if codigo=="SU03" else 1.)
        ficha=origen["secciones"][codigo]
        p,e=prisma([ficha["min_mm"],ficha["max_mm"]],ficha["eje"],ficha["pared_mm"],paso)
        s=Solido(p,e,69000.,.33)
        K,v=s.rigidez()
        np.testing.assert_allclose(v.sum(),ficha["volumen_mm3"],rtol=.012)
        elementos[codigo]=(s,K,v)
        print(codigo,len(p),len(e),flush=True)
    return elementos


def calcular(salida,destino,elementos,indice,nom,apoyar_superior=False):
    from cad.orugas6r.simulacion import cadena, herramienta_dh

    datos=leer(salida/"propiedades_r07.json")
    trayectoria=np.genfromtxt(salida/"trayectoria_r07.csv",delimiter=",",names=True)
    fila=trayectoria[indice]
    q=np.array([fila[f"q{j}_rad"] for j in range(1,7)])
    origenes,rot,ejes=cadena(q,datos)
    p_tcp,_=herramienta_dh(q,datos)
    posiciones={}
    masas={}
    coordenadas={}
    mapa={}
    total=0
    for codigo,(ele,_,v) in elementos.items():
        i={"AR10":1,"AR16":2}.get(codigo)
        puntos=ele.puntos if i is None else ele.puntos@rot[i].T+1000*origenes[i]
        posiciones[codigo]=Solido(puntos,ele.elems,ele.E,ele.nu)
        masas[codigo]=v*2.7e-6
        coordenadas[codigo]=np.arange(total,total+3*len(puntos))
        mapa[codigo]=total
        total+=3*len(puntos)
    Kbloques=[]
    potencial=np.zeros(total)
    for codigo in CODIGOS:
        local,k,_=elementos[codigo]
        i={"AR10":1,"AR16":2}.get(codigo)
        if i is not None:
            R=block_diag([csr_matrix(rot[i])]*len(local.puntos),format="csr")
            k=R@k@R.T
        Kbloques.append(k)
        potencial[coordenadas[codigo][2::3]]=-9.80665*masas[codigo]
    K=block_diag(Kbloques,format="csr")
    # Vínculos cinemáticos con rigidez regularizada grande frente a las piezas.
    uniones=[]
    def incluir(c1,j1,c2,j2,punto,rotulo):
        if min(len(j1),len(j2))<8:
            raise ValueError((c1,len(j1),c2,len(j2),rotulo))
        a=operador(posiciones[c1],j1,punto,mapa[c1],total)
        b=operador(posiciones[c2],j2,punto,mapa[c2],total)
        uniones.append((rotulo,csr_matrix(a-b)))
    for codigo,y in (("CH121",-105.),("CH122",105.)):
        bajo,alto=extremos(elementos[codigo][0],2)
        ar=recorte(elementos["CH10"][0],2,[60.,y,103.],[19.,17.,1.])
        ab=recorte(elementos["CH11"][0],2,[60.,y,173.],[19.,17.,1.])
        incluir("CH10",ar,codigo,bajo,[60.,y,103.],"Pie "+codigo)
        incluir("CH11",ab,codigo,alto,[60.,y,173.],"Cabeza "+codigo)
    pedestal_inf,pedestal_sup=extremos(elementos["SU03"][0],2)
    centro=recorte(elementos["CH11"][0],2,[60.,0.,208.],[30.,53.,1.])
    incluir("CH11",centro,"SU03",pedestal_inf,[60.,0.,214.],"Puente de pedestal")
    a0,a1=extremos(elementos["AR10"][0],0)
    b0,b1=extremos(elementos["AR16"][0],0)
    incluir("SU03",pedestal_sup,"AR10",a0,1000*origenes[1],"Pedestal a hombro")
    incluir("AR10",a1,"AR16",b0,1000*origenes[2],"Hombro a codo")
    for _,P in uniones:
        k_eq=np.array([3e6]*3+[2e9]*3)
        K += P.T@P.multiply(k_eq[:,None])
    soportes=np.concatenate(extremos(elementos["CH10"][0],1))
    fijos=mapa["CH10"]+(3*soportes[:,None]+np.arange(3)).ravel()
    if apoyar_superior:
        soportes=np.concatenate(extremos(elementos["CH11"][0],1))
        fijos=np.r_[fijos,mapa["CH11"]+(3*soportes[:,None]+np.arange(3)).ravel()]
    usados=np.unique(np.concatenate([mapa[c]+(3*s.elems.ravel()[:,None]+np.arange(3)).ravel()
                                     for c,s in posiciones.items()]))
    libres=np.setdiff1d(usados,fijos)
    asignacion={"Giro":("SU03",pedestal_sup),"Hombro":("AR10",a0),"Codo":("AR16",b0),
                "Rollo":("AR16",b1),"Inclinacion":("AR16",b1),"Brida":("AR16",b1),"Carga":("AR16",b1)}
    masa_extra=0.
    for k,(codigo,ids) in asignacion.items():
        d=datos["cuerpos"][k]
        masa=d["masa"] if k!="Carga" else 2.5
        i={"Giro":0,"Hombro":1,"Codo":2,"Rollo":3,"Inclinacion":4,"Brida":5,"Carga":5}[k]
        local=np.asarray(d["com"]).copy()
        if k=="Carga": local[0]+=datos["tcp_m"]
        cog=1000*(origenes[i]+rot[i]@local)
        if codigo in ALIAS and ALIAS[codigo]==k:
            m_sol=masas[codigo].sum()
            cog_sol=np.average(posiciones[codigo].puntos,axis=0,weights=masas[codigo])
            cog=(masa*cog-m_sol*cog_sol)/(masa-m_sol)
            masa-=m_sol
        masa_extra += masa
        f=np.array([0.,0.,-9.80665*masa])
        nod=posiciones[codigo].puntos[ids]
        origen_carga=nod.mean(axis=0)
        momento=np.cross(cog-origen_carga,f)
        potencial[coordenadas[codigo].reshape(-1,3)[ids].ravel()] += torsor(nod,f,momento,origen_carga).ravel()
    u=np.zeros(total)
    u[libres]=spsolve(K[libres,:][:,libres].tocsc(),potencial[libres])
    residuo=K@u-potencial
    reaccion=residuo[fijos].reshape(-1,3).sum(axis=0)
    carga_total=np.sum(potencial.reshape(-1,3),axis=0)
    residuo_total=float(np.linalg.norm(reaccion+carga_total))
    if residuo_total>1e-3: raise ArithmeticError(residuo_total)
    resultado={}
    dest=destino/nom
    dest.mkdir(exist_ok=True)
    for codigo,s in posiciones.items():
        u_local=u[coordenadas[codigo]]
        sig=s.tensiones(u_local)
        ub=float(np.linalg.norm(u_local.reshape(-1,3),axis=1).max())
        resultado[codigo]=dict(elementos=len(s.elems),sigma_max_MPa=float(sig.max()),
                               sigma_p99_MPa=float(np.percentile(sig,99)),u_max_mm=ub)
        guardar_campo(dest/f"{codigo}.npz",s,u_local,sig)
    P=operador(posiciones["AR16"],b1,p_tcp*1000,mapa["AR16"],total)
    def_tcp=P@u
    return dict(estado=nom,t_s=float(fila["t_s"]),q_deg=np.rad2deg(q).tolist(),masa_sobre_ruta_kg=masa_extra+sum(m.sum() for m in masas.values()),
                carga_total_N=carga_total.tolist(),reaccion_N=reaccion.tolist(),residuo_equilibrio_N=residuo_total,
                u_TCP_mm=def_tcp[:3].tolist(),u_TCP_norma_mm=float(np.linalg.norm(def_tcp[:3])),piezas=resultado)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--h",type=float,default=7.)
    p.add_argument("--nivel",default="nominal")
    p.add_argument("--apoyar-superior",action="store_true")
    a=p.parse_args()
    salida=a.salida.resolve()
    os.environ["AETHER_CONFIG_CAD"]=str(salida/"configuracion_cad.json")
    dst=salida/"volumen3d/ensamble"
    m=preparar(dst,a.h)
    tabla=np.genfromtxt(salida/"trayectoria_r07.csv",delimiter=",",names=True)
    casos={}
    resumen=leer(salida/"simulaciones_criticas/estructura/resumen.json")
    picos=resumen["barridos"]["estatica"]["respuestas"]
    for nombre,criterio in (("extension","TCP_mm"),("deposito","AR16_MPa")):
        t=picos[criterio]["t_s"]
        i=int(np.argmin(abs(tabla["t_s"]-t)))
        if abs(tabla["t_s"][i]-t)>1e-8:
            raise ValueError(f"La trayectoria no contiene el instante crítico de {criterio}.")
        casos[nombre]=calcular(salida,dst,m,i,a.nivel+"_"+nombre,a.apoyar_superior)
        print(nombre,casos[nombre]["u_TCP_norma_mm"],flush=True)
    origen=leer(dst/"geometria_cad.json")
    (dst/f"resumen_{a.nivel}.json").write_text(json.dumps(dict(sha256_cad=origen["sha256_cad"],h_mm=a.h,casos=casos),indent=2)+"\n")


if __name__=="__main__":
    main()
