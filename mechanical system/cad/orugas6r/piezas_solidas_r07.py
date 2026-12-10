"""Submodelos estáticos tridimensionales por pieza del CAD R07."""

import argparse
import json
import os
from pathlib import Path
from subprocess import CalledProcessError
import sys

import numpy as np
from scipy.sparse.linalg import spsolve

sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from cad.orugas6r.elasticidad_3d_r07 import Solido, mallar, guardar_campo, torsor

ROT_Y=np.array(((0,0,1),(0,1,0),(-1,0,0)))
ROT_X=np.array(((1,0,0),(0,0,-1),(0,1,0)))
PIEZAS=("AR032","AR08","AR14","AR17","AR19","AR24","PI071","PI072","PI01",
        "PI041","PI042","PI051","PI052","PI053","AR07","AR13")


def leer(ruta):
    return json.loads(ruta.read_text(encoding="utf-8"))


def indices(p, campo):
    return np.flatnonzero(campo(*p.T))


def banda(p,eje,a,b):
    return np.flatnonzero((p[:,eje]>=a)&(p[:,eje]<=b))


def contacto_y(p, yr, xr, zr, dr, esp):
    x,y,z=p.T
    return np.flatnonzero((abs(y-yr)<esp)&(abs(np.hypot(x-xr,z-zr)-dr)<.45))


def extremos_par(p,eje,anchura=.09):
    xx=p[:,eje]
    return banda(p,eje,xx.min()-.001,xx.min()+anchura),banda(p,eje,xx.max()-anchura,xx.max()+.001)


def cerca(p,centro,tamano):
    x=np.linalg.norm(p-np.asarray(centro),axis=1)
    i=np.flatnonzero(x<tamano)
    return i if len(i)>=12 else np.argsort(x)[:24]


def tomar_torsores(salida,junta,criterio):
    subconj=leer(salida/"simulaciones_criticas/subconjuntos/resumen_subconjuntos_r07.json")
    p=subconj["juntas_impacto"][criterio][f"J{junta}"]
    archivo=salida/"simulaciones_criticas/impacto"/f"impacto_{p['caso']}_r07.csv"
    traza=np.genfromtxt(archivo,delimiter=",",names=True)
    d=traza[np.argmin(abs(traza["t_s"]-p["t_s"]))]
    F=np.array([d[f"J{junta}_F{ej}_N"] for ej in "xyz"])
    M=np.array([d[f"J{junta}_M{ej}_Nm"] for ej in "xyz"])
    R=ROT_X if junta in (2,3,5) else ROT_Y
    return R@F,R@M,p


def retencion(salida, modo):
    t=leer(salida/"simulaciones_criticas/subconjuntos/resumen_subconjuntos_r07.json")
    c=t["retencion_impacto"][modo]
    traza=np.genfromtxt(salida/"simulaciones_criticas/impacto"/f"impacto_{c['caso']}_r07.csv",
                        delimiter=",",names=True)
    d=traza[np.argmin(abs(traza["t_s"]-c["t_s"]))]
    return np.array([d[f"F{ej}_N"] for ej in "xyz"]),np.array([d[f"M{ej}_Nm"] for ej in "xyz"]),c


def condiciones(salida,codigo,p):
    if codigo in ("AR032","AR08","AR07","AR14","AR13","AR17","AR19","AR24","PI01"):
        j={"AR032":2,"AR08":2,"AR07":2,"AR14":3,"AR13":3,"AR17":4,"AR19":4,"AR24":6,"PI01":6}[codigo]
        F,M,c=tomar_torsores(salida,j,"momento" if codigo in ("AR07","AR13") else "fuerza")
        origen=[0.,0.,0.]
        if codigo=="AR032":
            fijo=indices(p,lambda x,y,z:z<33)
            carga=contacto_y(p,65,0,96,23.5,9)
            origen=[0,65,96]
            descripcion="Base inferior de la horquilla empotrada; torsor completo de J2 al asiento contralateral."
        elif codigo in ("AR08","AR14"):
            r=34. if codigo=="AR08" else 29.
            y=-45. if codigo=="AR08" else 38.
            fijo=indices(p,lambda x,yy,z:(abs(np.hypot(x,z)-r)<.6)&(x>r*.25))
            carga=contacto_y(p,y,0.,0.,14.54,40)
            origen=[0,y,0]
            descripcion="Sector exterior unido a eslabón; torsor en furo de eje, con rigidez ideal de interfaz."
        elif codigo in ("AR07","AR13"):
            pa,pb=extremos_par(p,1,.08)
            fijo=pa if codigo=="AR07" else pb
            carga=contacto_y(p,-45 if codigo=="AR07" else 38,0,0,14.5,21)
            descripcion="Extremo de referencia empotrado; carga en cubo. Caso de cribado con una sola reacción."
        elif codigo=="AR17":
            fijo=indices(p,lambda x,y,z:(x<366.10)&(y>21))
            carga=indices(p,lambda x,y,z:(x>376.88)&(y<20))
            origen=[377,0,0]
            descripcion="Empotramiento de la cara hacia el tubo; carga en la cara de unión a J4."
        elif codigo in ("AR19","AR24"):
            fijo,carga=extremos_par(p,0,.11)
            origen=[p[:,0].max(),0,0]
            descripcion="Traslado de torsor entre caras axiales de la interfaz."
        else:
            fijo=indices(p,lambda x,y,z:(x<.15)&(np.hypot(y,z)<26))
            carga=indices(p,lambda x,y,z:(x>49)&(np.hypot(y,z)>23))
            origen=[50.,0.,0.]
            descripcion="Apoyo en la interfaz con J6; torsor en los puntos de descarga de la brida."
        return fijo,carga,F,M,c,origen,descripcion
    if codigo in ("PI071","PI072"):
        F,M,c=retencion(salida,"raiz_mordaza")
        fijo=np.concatenate([contacto_y(p,0,48.5,z,6.23,10.1) for z in (-15.5,15.5)])
        carga=indices(p,lambda x,y,z:x>96.)
        origen=[90.,(1 if codigo=="PI071" else -1)*60.,0.]
        descripcion="Aros de casquillo empotrados y torsor de la carga asignado entero a una mordaza. Misma cota para ambos lados."
        return fijo,carga,F,M,c,origen,descripcion
    if codigo in ("PI041","PI042"):
        F,M,c=retencion(salida,"apoyo_guia")
        lado=-1 if codigo=="PI041" else 1
        fijo=indices(p,lambda x,y,z:(abs(y-lado*79.)<.11)&(abs(z)>16))
        carga=np.concatenate([contacto_y(p,lado*82.5,48.5,z,5.05,4.0) for z in (-15.5,15.5)])
        fuerza=np.array([F[0],0,F[2]])*.5
        descripcion="Mitad de la fuerza radial de la pinza repartida en dos agujeros del cartucho; cara de unión inmóvil."
        return fijo,carga,fuerza,np.zeros(3),c,[48.5,lado*82.5,0.],descripcion
    if codigo in ("PI051","PI052"):
        r=leer(salida/"simulaciones_criticas/guias/resumen_guias_r07.json")["guias"][codigo]["impacto"]
        c={"caso":r["caso"],"t_s":r["t_s"]}
        lado=r["lado"]
        z=-15.5 if codigo=="PI051" else 15.5
        fijo=np.r_[contacto_y(p,lado*47.,48.5,z,5.,2.),
                   contacto_y(p,lado*82.5,48.5,z,5.,2.9)]
        d=[]
        for y,clave in ((54,"F1_xz_N"),(66,"F2_xz_N")):
            f1,f3=r[clave]
            ids=contacto_y(p,lado*y,48.5,z,5.,2.)
            d.append((ids,[f1,0,f3],np.zeros(3),[48.5,lado*y,z]))
        descripcion="Guía completa. Dos apoyos radiales idealizados y dos fuerzas del reparto de la pinza, sobre el lado crítico."
        return fijo,d,None,None,c,None,descripcion
    pa,pb=extremos_par(p,1,.25)
    return pa,pb,np.array([0.,36.,0.]),np.array([0.,.04297,0.]),{"caso":"cierre con precarga","t_s":2.75},[48.,0.,0.],\
        "Husillo con fuerza axial y torsión de cierre. Rosca bilateral representada por el sólido CAD."


def fijaciones(salida,codigo,p):
    soporte=leer(salida/"frenos_orugas_r07.json")["soporte"]
    estabil=leer(salida/"estabilizadores_r07.json")
    orugas=leer(salida/"simulaciones_criticas/subconjuntos/resumen_subconjuntos_r07.json")["orugas"]
    m=leer(salida/"simulaciones_criticas/estructura/resumen.json")["barridos"]["estatica"]["respuestas"]["TCP_mm"]
    caso="cota de diseño"
    fuerza=np.zeros(3)
    # La orientación de la fuerza de cada réplica se define en el eje local de su montaje.
    if codigo in ("PAI01","ELI01"):
        cb=2*max(orugas["contacto"]["I"]["valor"],orugas["contacto"]["D"]["valor"])
        normal=500.
        fijo,carga=extremos_par(p,2,1.1)
        fuerza=np.array([cb,0,-normal])
        descripcion="Cota por una zapata: 500 N normal y suma conservadora de máximos tangenciales; cara opuesta apoyada."
    elif codigo in ("PEI01","ETIE","ETIF"):
        eje=int(np.argmax(np.ptp(p,axis=0)))
        v=p[:,eje]
        ancho=np.ptp(v)
        fijo=np.flatnonzero(abs(v-v.mean())>.34*ancho)
        carga=np.flatnonzero(abs(v-v.mean())<.13*ancho)
        magnitud=estabil["carga_compresion_por_apoyo_N"] if codigo!="PEI01" else 500.
        fuerza[(eje+1)%3]=magnitud
        descripcion="Doble apoyo extremo; carga transversal en el tercio central del pasador."
    elif codigo in ("BC04IP1","ETIS1","FOIT1","SU021"):
        eje=int(np.argmax(np.ptp(p,axis=0)))
        v=p[:,eje]
        fijo,carga=extremos_par(p,eje,.13*np.ptp(v))
        f={"BC04IP1":500.,"ETIS1":550.,"FOIT1":soporte["fuerza_tangencial_por_M6_N"],
           "SU021":float(m["valor"])*10.}[codigo]
        fuerza[(eje+1)%3]=f
        descripcion="Cota de cortante de la interfaz asignada a un tornillo. Extremo roscado inmóvil y carga en cabeza."
        if codigo in ("ETIS1","SU021"):
            fuerza[eje]=max(600.,2*f)
            descripcion+=" Tensión axial de sensibilidad."
    else:
        raise ValueError(codigo)
    return fijo,carga,fuerza,np.zeros(3),{"caso":caso,"t_s":None},p[carga].mean(axis=0),descripcion


def materiales(d,codigo):
    material=d.get("material","Acero")
    if "7075" in material: return 71700.,.33
    if "6061" in material or codigo=="ELI01": return 69000.,.33
    if codigo=="PAI01": return 35.,.45
    if "17-4" in material: return 197000.,.29
    return 205000.,.30


def detalle_j5(salida,codigo,p):
    datos=leer(salida/"volumen3d/j5/resumen_j5_3d.json")["casos"]["impacto_ajuste_nominal"]
    c={k:datos[k] for k in ("caso","t_s","q_deg")}
    tau=abs(datos["momento_externo_Nm"][1])
    fase=codigo in ("AB5CE","AF5F")
    ox=88. if fase else 0.
    x,y,z=p.T
    r=np.hypot(x-ox,z)
    if codigo=="AR23":
        fijo=np.flatnonzero(abs(r-9.)<.12)
        carga=np.flatnonzero((abs(x-10.)<.045)&(np.hypot(y,z)<6.02))
        return fijo,carga,np.asarray(datos["fuerza_externa_N"]),np.asarray(datos["momento_externo_Nm"]),c,[0.,0.,0.],\
            "Torsor de la muñeca en la cara de J6. Alojamiento de 18 mm fijado al eje idealmente."
    if codigo in ("AB5CI","AB5CE"):
        ri,re=(7.5,8.22) if codigo=="AB5CI" else (9.78,10.5)
        margen=.30
        fijo=np.flatnonzero(abs(r-(ri if codigo=="AB5CI" else re))<margen)
        cargas=[]
        for i,q in enumerate(datos["fuerzas_bolas_N"]):
            if q<1e-3:
                continue
            a=i*np.pi/4
            d=np.array([np.cos(a),0,np.sin(a)])
            centro=np.array([ox,30.5,0.])+d*(re if codigo=="AB5CI" else ri)
            disponible=np.setdiff1d(np.argsort(np.linalg.norm(p-centro,axis=1)),fijo,assume_unique=False)
            candidatos=np.flatnonzero(abs(r-(re if codigo=="AB5CI" else ri))<.20)
            orden=candidatos[np.argsort(np.linalg.norm(p[candidatos]-centro,axis=1))]
            carga=np.array([j for j in orden if j not in fijo[:]][:24])
            if len(carga)<8:
                carga=disponible[np.argsort(np.linalg.norm(p[disponible]-centro,axis=1))[:24]]
            cargas.append((carga,(-1 if codigo=="AB5CI" else 1)*q*d,np.zeros(3),centro))
        return fijo,cargas,None,None,c,None,"Aro cilíndrico montado y fuerzas normales por bola del modelo ensamblado."
    if codigo in ("AB5R","AB5N"):
        fijo,carga=extremos_par(p,1,.025)
        return fijo,carga,np.array([0,-60.,0]),np.zeros(3),c,[0.,y.max(),0.],\
            "Precarga axial de 60 N con un asiento fijo. Rosca de tuerca equivalente por cara terminal."
    if codigo=="AF5K":
        fijo,carga=extremos_par(p,2,.025)
        fuerza=np.array([0.,0.,tau/.00625])
        return fijo,carga,fuerza,np.zeros(3),c,p[carga].mean(axis=0),\
            "Carga de chapa por torsión de freno a 6,25 mm. Flanco opuesto empotrado."
    extremo=extremos_par(p,1,.025)
    fijo,carga=extremo
    if codigo=="AF5C":
        return fijo,carga,np.zeros(3),[0.,tau,0.],c,[0.,y.max(),0.],\
            "El par del freno atraviesa el cubo. Cara proximal empotrada y torsor distribuido en el extremo."
    return fijo,carga,np.array([0.,360.,0.]),[0.,tau,0.],c,[88.,y.max(),0.],\
        "Plato de reacción con cierre de 360 N y par transmitido. Apoyo ideal de la cara posterior."


def simular(salida,destino,codigo,cad,datos,h,funcion,gmsh):
    ruta=destino/codigo
    algoritmo=5 if codigo=="PI01" else None
    p,e=mallar(cad,ruta,h,gmsh,algoritmo)
    if len(e)>24000:
        h *= (len(e)/21000)**(1/3)*1.04
        p,e=mallar(cad,ruta,h,gmsh,algoritmo)
    if len(e)>42000:
        raise ArithmeticError(f"{len(e)} elementos exceden el límite del piloto de una pieza")
    E,nu=materiales(datos,codigo)
    s=Solido(p,e,E,nu)
    K,v=s.rigidez()
    error_volumen=float(abs(v.sum()/datos["volumen_mm3"]-1))
    if error_volumen>.09: raise ArithmeticError(f"volumen: {error_volumen:.2%}")
    fijo,carga,F,M,caso,origen,descripcion=funcion(salida,codigo,p)
    fijo=np.unique(fijo)
    assert len(fijo)>=6
    pares=[(carga,F,M,origen)] if F is not None else carga
    pot=np.zeros((len(p),3))
    for ids,f,m,origin in pares:
        ids=np.setdiff1d(np.unique(ids),fijo)
        assert len(ids)>=8,(codigo,len(ids))
        pot[ids]+=torsor(p[ids],f,np.asarray(m)*1000.,origin)
    activos=np.unique(e)
    libres=(3*np.setdiff1d(activos,fijo)[:,None]+np.arange(3)).ravel()
    N=np.zeros(3*len(p))
    N[libres]=spsolve(K[libres,:][:,libres].tocsc(),pot.ravel()[libres])
    R=(K@N).reshape(-1,3)-pot
    error=float(np.linalg.norm(R[fijo].sum(axis=0)+pot.sum(axis=0)))
    desviacion=float(np.max(abs(R.ravel()[libres])))
    if not np.isfinite(N).all() or error>1e-3 or desviacion>1e-3:
        raise ArithmeticError(f"Equilibrio de {codigo}: {error:g} N; residuo libre {desviacion:g} N")
    tensiones=s.tensiones(N)
    guardar_campo(ruta/"campo_3d.npz",s,N,tensiones)
    (ruta/"malla.msh").unlink()
    (ruta/"malla.geo").unlink()
    reporte=dict(caso=caso["caso"],instante_s=caso["t_s"],postura_deg=caso.get("q_deg"),
                 hipotesis=descripcion, elementos=len(e),nodos=len(p),nodos_apoyo=len(fijo),
                 modulo_MPa=E,nu=nu,paso_malla_mm=h,error_volumen=error_volumen,error_equilibrio_N=error,
                 residuo_libre_N=desviacion,fuerza_N=pot.sum(axis=0).tolist(),
                 sigma_max_MPa=float(tensiones.max()),sigma_p99_MPa=float(np.percentile(tensiones,99.)),
                 u_max_mm=float(np.max(np.linalg.norm(N.reshape(-1,3),axis=1))),archivo=f"{codigo}/campo_3d.npz")
    return reporte


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--lote",choices=("brazo","fijaciones"),required=True)
    p.add_argument("--piezas",nargs="+")
    p.add_argument("--gmsh",default="gmsh")
    p.add_argument("--detalle-j5",action="store_true")
    a=p.parse_args()
    root=a.salida.resolve()
    os.environ["AETHER_CONFIG_CAD"]=str(root/"configuracion_cad.json")
    ds=root/"volumen3d"/("j5_piezas" if a.detalle_j5 else a.lote)
    ds.mkdir(exist_ok=True)
    origen=root/"volumen3d/j5/cad" if a.detalle_j5 else ds/"cad"
    brazo=a.lote=="brazo"
    datos=leer(origen/("geometria_brazo_3d_r07.json" if brazo else "geometria_fijaciones_r07.json"))
    piezas=datos["piezas" if brazo else "modelos"]
    codigos=a.piezas or (("AR23","AB5CI","AB5CE","AB5R","AB5N","AF5K","AF5C","AF5F") if a.detalle_j5
                         else PIEZAS if brazo else tuple(piezas))
    archivo=ds/f"resumen_{a.lote}_3d_r07.json"
    salida=leer(archivo) if archivo.exists() else {}
    if salida.get("sha256_cad")!=datos["sha256_cad"]:
        salida=dict(sha256_cad=datos["sha256_cad"],piezas={},incidencias={})
    for codigo in codigos:
        try:
            L=np.max(np.ptp(piezas[codigo]["caja_mm"],axis=0))
            h=max(2.6,L/8.)
            if codigo in ("AR08","AR14"): h=13.
            if codigo.startswith("PI05"): h=8.
            if codigo in ("PI01","PI041","PI042","AR24"): h=4.
            f=condiciones if brazo else fijaciones
            if a.detalle_j5:
                h=max(1.5,L/13.)
                f=detalle_j5
            info=simular(root,ds,codigo,origen/f"{codigo}.{'step' if brazo else 'brep'}",
                         piezas[codigo],h,f,a.gmsh)
            salida["piezas"][codigo]=info
            salida["incidencias"].pop(codigo,None)
            print(codigo,info["elementos"],info["sigma_max_MPa"],flush=True)
        except CalledProcessError:
            registro=ds/codigo/"gmsh.log"
            errores=[l.partition(":")[2].strip() for l in registro.read_text().splitlines()
                     if "Invalid boundary mesh" in l]
            motivo=errores[0] if errores else "El mallado volumétrico no terminó."
            salida["incidencias"][codigo]=motivo
            print(codigo,"pendiente",motivo,flush=True)
        except (ValueError,ArithmeticError,AssertionError) as ex:
            salida["incidencias"][codigo]=str(ex) or type(ex).__name__
            print(codigo,"pendiente",type(ex).__name__,str(ex),flush=True)
        archivo.write_text(json.dumps(salida,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":
    main()
