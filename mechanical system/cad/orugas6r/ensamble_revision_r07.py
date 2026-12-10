"""Equilibrio tridimensional del R07 completo con sólidos principales e interfaces reducidas."""

import argparse
from hashlib import file_digest
import json
from pathlib import Path
import sys

import numpy as np
from scipy.sparse import block_diag, coo_matrix, csr_matrix, vstack
from scipy.sparse.linalg import splu

sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from cad.orugas6r.elasticidad_3d_r07 import Solido, caras_externas, guardar_campo, mallar, torsor
from cad.orugas6r.ensamblaje_flexible_r07 import R_SENSOR_J6
from cad.orugas6r.ensamble_solido_r07 import preparar
from cad.orugas6r.inventario_cargas_r07 import Estado, cinem_alcance
from cad.orugas6r.pi01_solido_r07 import TetraedroLineal


MARCOS = ("Base","Giro","Hombro","Codo","Rollo","Inclinacion","Brida","Carga")
PARTES = {"CH01":0,"CH03I":0,"CH03D":0,"TA02":0,"SU04":0,
          "AR032":1,"AR20":4,"AR23":5}


def leer(p):
    return json.loads(p.read_text())


def sha(ruta):
    with ruta.open("rb") as f:
        return file_digest(f,"sha256").hexdigest()


def extraer_casos(salida):
    estructura = leer(salida/"simulaciones_criticas/estructura/resumen.json")
    static = estructura["barridos"]["estatica"]["respuestas"]["TCP_mm"]
    zonas = estructura["envolvente_impacto"]
    metal = max((v for v in zonas.values() if "U" in v),key=lambda v:v["U"])
    directorio = salida/"simulaciones_criticas/impacto"
    archivos = {}
    for ruta in sorted(directorio.glob("impacto_*_r07.csv")):
        clave = ruta.name.removeprefix("impacto_").removesuffix("_r07.csv")
        d=np.genfromtxt(ruta,names=True,delimiter=",")
        f=np.column_stack([d[f"J6_F{e}_N"] for e in "xyz"])
        magnitud=np.linalg.norm(f,axis=1)
        i=int(magnitud.argmax())
        archivos[clave]=(ruta,d,i,float(magnitud[i]))
    nombre_j6=max(archivos,key=lambda k:archivos[k][3])
    campos = lambda d,patron: np.array([d[patron.format(j)] for j in range(1,7)])

    def impacto(clave, t, indice=None):
        ruta,d,i0,_ = archivos[clave]
        i = i0 if indice is None else int(np.argmin(abs(d["t_s"]-t)))
        d=d[i]
        e=Estado(clave,str(ruta.relative_to(salida)),i+2,"dinamico",float(d["t_s"]),
                 campos(d,"q{}_rad"),campos(d,"qd{}_rad_s"),campos(d,"qdd{}_rad_s2"),2.,False,impacto=True)
        wrench = tuple(np.array([d[f"J6_{k}{x}_{u}"] for x in "xyz"]) for k,u in (("F","N"),("M","Nm")))
        return e,wrench

    ruta=salida/"trayectoria_r07.csv"
    d=np.genfromtxt(ruta,names=True,delimiter=",")
    i=int(np.argmin(abs(d["t_s"]-static["t_s"])))
    e=Estado(static["caso"],ruta.name,i+2,"estatico",float(d["t_s"][i]),
             campos(d[i],"q{}_rad"),np.zeros(6),np.zeros(6),2.5,False)
    return {"extension":(e,None),"marco":impacto(metal["caso"],metal["t_s"],metal["indice"]),
            "j6":impacto(nombre_j6,None)}


def solidos(salida, destino, h, gmsh):
    datos=leer(destino/"cad/geometria_brazo_3d_r07.json")
    formas=preparar(salida/"volumen3d/ensamble",h)
    for codigo in PARTES:
        tamano = h*.66 if codigo in {"SU04","AR032","AR20"} else h if codigo!="AR23" else h*.45
        ruta=destino/"malla"/codigo
        lineal = codigo!="AR23"
        p,e=mallar(destino/"cad"/f"{codigo}.brep",ruta,tamano,gmsh,orden=1 if lineal else 2)
        if len(e)>(49000 if lineal else 18500):
            raise ArithmeticError(f"{codigo}: {len(e)} elementos superan el límite local.")
        s=(TetraedroLineal if lineal else Solido)(p,e,69000.,.33)
        K,v=s.rigidez()
        np.testing.assert_allclose(v.sum(),datos["piezas"][codigo]["volumen_mm3"],rtol=.035)
        formas[codigo]=(s,K,v)
        (ruta/"malla.msh").unlink()
        print(codigo,len(e),flush=True)
    return formas


def mapa_rigido(p, indices, c):
    r=p[indices]-c
    x,y,z=r.T
    o=np.zeros(len(x))
    skew=np.array([[o,z,-y],[-z,o,x],[y,-x,o]]).transpose(2,0,1)
    D=np.concatenate((np.tile(np.eye(3),(len(x),1,1)),skew),axis=2).reshape(-1,6)
    return np.linalg.pinv(D)


def resolver_interfaces(K, B, f, libres, mapas, puntos):
    """Condensación exacta del sistema acoplado a las coordenadas de las interfaces."""
    print("Grados activos",len(libres),"interfaces",B.shape[0],flush=True)
    libres_nodos=np.unique(libres[::3]//3)
    anclajes=[]
    for mapa in mapas.values():
        posibles=np.intersect1d(libres_nodos,mapa[:,0]//3)
        p=puntos[posibles]
        extremos=p-p[0]
        j=int(np.argmax(np.linalg.norm(extremos,axis=1)))
        k=int(np.argmax(np.linalg.norm(np.cross(extremos,extremos[j]),axis=1)))
        anclajes.extend((3*posibles[[0,j,k],None]+np.arange(3)).ravel())
    # Los anclajes de factorización se cancelan en el complemento de Schur.
    T=coo_matrix((np.full(len(anclajes),300.),(np.arange(len(anclajes)),anclajes)),
                 shape=(len(anclajes),K.shape[0])).tocsr()
    A=(K+T.T@T)[libres,:][:,libres].tocsr()
    C=vstack((B,T),format="csr")[:,libres]
    signos=np.r_[np.ones(B.shape[0]),-np.ones(T.shape[0])]
    S=np.diag(signos)
    b=np.zeros(len(signos))
    partes=[]
    for codigo,mapa in mapas.items():
        ini,fin=np.searchsorted(libres,[mapa.min(),mapa.max()+1])
        g=slice(ini,fin)
        Cg=C[:,g]
        filas=np.unique(Cg.nonzero()[0])
        Cg=Cg[filas].tocsr()
        L=splu(A[g,g].tocsc())
        provisional=L.solve(f[libres[g]])
        S[np.ix_(filas,filas)]+=Cg@L.solve(Cg.T.toarray())
        b[filas]+=Cg@provisional
        partes.append((g,filas,Cg,L,provisional))
        print("Bloque",codigo,fin-ini,"puertos",len(filas),flush=True)
    multiplicadores=np.linalg.solve((S+S.T)*.5,b)
    u=np.zeros(len(libres))
    for g,filas,Cg,L,provisional in partes:
        u[g]=provisional-L.solve(Cg.T@multiplicadores[filas])
    return u,float(np.max(np.abs(S@multiplicadores-b)))


def ensamblar(salida,destino,formas,estado,carga_ext,id_caso):
    datos=leer(salida/"propiedades_r07.json")
    fichas=leer(salida/"simulaciones_criticas/inventario/propiedades_posiciones_r07.json")
    p,R,w,alfa,a=cinem_alcance(estado,datos)
    origen=1000*p
    marcos={**{k:0 for k in formas},**PARTES,"AR10":2,"AR16":3}
    mapas={}
    ensamblados={}
    superficies={}
    K_bloques=[]
    masa_nodal={}
    n=0
    for codigo,(s,K,v) in formas.items():
        i=marcos[codigo]
        puntos=s.puntos@R[i].T+origen[i]
        ensamblados[codigo]=type(s)(puntos,s.elems,s.E,s.nu)
        mapas[codigo]=n+np.arange(3*len(puntos)).reshape(-1,3)
        n+=3*len(puntos)
        superficie, _=caras_externas(s.elems)
        superficies[codigo]=np.unique(superficie)
        if i:
            rot=block_diag([csr_matrix(R[i])]*len(puntos),format="csr")
            K=rot@K@rot.T
        K_bloques.append(K)
        masa_nodal[codigo]=v*2.70e-6
    K=block_diag(K_bloques,format="csr")
    del K_bloques
    fuerzas=np.zeros(n)

    def parche(codigo,centro):
        ids=superficies[codigo]
        distancia=np.linalg.norm(ensamblados[codigo].puntos[ids]-centro,axis=1)
        return ids[np.argsort(distancia)[:24]]

    uniones=[]
    def comunicar(c1,c2,centro,rigidez=(4.7e4,3e7)):
        columnas, matrices=[],[]
        for signo,codigo in ((1,c1),(-1,c2)):
            ids=parche(codigo,centro)
            columnas.extend(mapas[codigo][ids].ravel())
            matrices.append(signo*mapa_rigido(ensamblados[codigo].puntos,ids,centro))
        A=csr_matrix((np.concatenate(matrices,axis=1).ravel(),
                      (np.repeat(np.arange(6),len(columnas)),np.tile(columnas,6))),shape=(6,n))
        uniones.append(A.multiply(np.sqrt(np.repeat(rigidez,3))[:,None]))

    for lado,signo in (("CH03I",1),("CH03D",-1)):
        y=134.*signo
        for x in (-115.,125.):
            comunicar("CH01",lado,[x,y,36.])
        for travesano,z in (("CH10",90.),("CH11",194.),("TA02",210.)):
            comunicar(travesano,lado,[60.,y,z])
    for codigo,y in (("CH121",-105.),("CH122",105.)):
        comunicar("CH10",codigo,[60.,y,103.])
        comunicar(codigo,"CH11",[60.,y,173.])
    for y in (-35.,35.):
        comunicar("CH11","TA02",[60.,y,208.])
        comunicar("TA02","SU03",[60.,y,216.])
        comunicar("SU03","SU04",[60.,y,274.])
    comunicar("SU04","AR032",origen[1]+R[1]@[0.,57.,18.])
    comunicar("AR032","AR10",origen[2]+R[1]@[0.,57.,0.])
    comunicar("AR10","AR16",origen[3])
    comunicar("AR16","AR20",origen[4])
    for lado in (-1.,1.):
        comunicar("AR20","AR23",origen[5]+R[4]@[0.,28.*lado,0.],(7e4,4e7))

    soportes=[]
    for nombre,signo in (("CH03I",1),("CH03D",-1)):
        pp=ensamblados[nombre].puntos
        idx=np.flatnonzero((abs(pp[:,1]-138*signo)<.035)&(abs(pp[:,0])>103)&(pp[:,2]<103.))
        if len(idx)<12:
            raise ValueError(f"Zona de apoyos insuficiente en {nombre}.")
        soportes.extend(mapas[nombre][idx].ravel())
    fijos=np.array(soportes)
    fij_id=fijos[::3]
    nodos_globales=np.concatenate([s.puntos for s in ensamblados.values()])

    def aceleracion(i,r):
        return a[i]+np.cross(alfa[i],r)+np.cross(w[i],np.cross(w[i],r))

    for codigo,s in ensamblados.items():
        i=marcos[codigo]
        acc=aceleracion(i,s.puntos/1000.-p[i])
        fuerzas[mapas[codigo]]=-masa_nodal[codigo][:,None]*(estado.gravedad+acc)

    # El torsor J6 engloba la brida, dedos y portacarga en impacto.
    referencia={0:"CH01",1:"AR032",2:"AR10",3:"AR16",4:"AR20",5:"AR23",6:"AR23",7:"AR23"}
    cargas_montaje={}
    sumas={i:[np.zeros(3),np.zeros(3)] for i in referencia}
    masas=0.
    condensadas=0
    for v in fichas["posiciones"]:
        if v["id"] in formas:
            masas+=v["masa_kg"]
            continue
        i=MARCOS.index(v["cuerpo"])
        masa=v["masa_kg"]
        if i==7:
            masa*=estado.carga/datos["cuerpos"]["Carga"]["masa"]
        masas+=masa
        if carga_ext is not None and i>=6:
            condensadas+=1
            continue
        r=R[i]@v["centro_m"]
        F=-masa*(estado.gravedad+aceleracion(i,r))
        I=R[i]@v["inercia_kg_m2"]@R[i].T*(masa/v["masa_kg"])
        M=-(I@alfa[i]+np.cross(w[i],I@w[i]))+np.cross(r,F)
        sumas[i][0]+=F
        sumas[i][1]+=M
    if carga_ext is not None:
        RS=R[6]@R_SENSOR_J6
        sumas[6]=[RS@carga_ext[0],RS@carga_ext[1]]
    for i,(f,m) in sumas.items():
        k=referencia[i]
        centro=origen[i] if i else ensamblados[k].puntos.mean(axis=0)
        if not i:
            m = m-np.cross(centro/1000.,f)
        ids=parche(k,centro)
        fuerzas[mapas[k][ids]]+=torsor(ensamblados[k].puntos[ids],f,1000*m,centro)
        cargas_montaje[MARCOS[i]]={"F_N":f.tolist(),"M_Nm":m.tolist(),"origen_mm":centro.tolist()}

    activos=np.unique(np.concatenate([mapas[k][s.elems.ravel()].ravel() for k,s in ensamblados.items()]))
    libres=np.setdiff1d(activos,fijos)
    B=vstack(uniones,format="csr")
    u=np.zeros(n)
    u[libres],error_interfaz=resolver_interfaces(K,B,fuerzas,libres,mapas,nodos_globales)
    desequilibrio=K@u+B.T@(B@u)-fuerzas
    reaccion=desequilibrio[fijos].reshape(-1,3)
    F=fuerzas.reshape(-1,3).sum(axis=0)
    M=np.cross(nodos_globales,fuerzas.reshape(-1,3)).sum(axis=0)
    res_f=np.linalg.norm(reaccion.sum(axis=0)+F)
    res_m=np.linalg.norm(np.cross(nodos_globales[fij_id//3],reaccion).sum(axis=0)+M)
    res_libre=float(np.max(np.abs(desequilibrio[libres])))
    if res_f>.003 or res_m>.5 or res_libre>.003 or not np.isfinite(u).all():
        raise ArithmeticError((res_f,res_m,res_libre,error_interfaz))
    resultados={}
    ruta=destino/id_caso
    ruta.mkdir(exist_ok=True)
    for k,s in ensamblados.items():
        uk=u[mapas[k]].ravel()
        sig=s.tensiones(uk)
        resultados[k]=dict(elementos=len(sig),sigma_max_MPa=float(sig.max()),
                           sigma_p99_MPa=float(np.percentile(sig,99)),
                           u_max_mm=float(np.linalg.norm(uk.reshape(-1,3),axis=1).max()))
        guardar_campo(ruta/f"{k}.npz",s,uk,sig)
    ext=origen[7]
    idx=parche("AR23",origen[6])
    u_tcp=mapa_rigido(ensamblados["AR23"].puntos,idx,ext)@u[mapas["AR23"][idx]].ravel()
    return dict(caso=estado.caso,t_s=estado.t_s,q_deg=np.rad2deg(estado.q).tolist(),masa_kg=masas,
                posiciones=len(fichas["posiciones"]),posiciones_terminales_condensadas=condensadas,
                rama_critica=max(resultados,key=lambda k:resultados[k]["sigma_p99_MPa"]),
                fuerza_N=F.tolist(),momento_Nm=(M/1000).tolist(),
                residuo_equilibrio_N=float(res_f),residuo_momento_Nmm=float(res_m),
                residuo_libre_N=res_libre,error_condensacion=error_interfaz,
                u_TCP_norma_mm=float(np.linalg.norm(u_tcp[:3])),cargas=cargas_montaje,piezas=resultados,
                sha256_carga=sha(salida/estado.archivo))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--gmsh",default="gmsh")
    p.add_argument("--h",type=float,default=16.)
    p.add_argument("--destino",type=Path)
    p.add_argument("--casos",nargs="+",choices=("extension","marco","j6"))
    a=p.parse_args()
    destino=a.salida/"volumen3d/revision"
    ruta=a.destino or destino/"ensamble"
    ruta.mkdir(parents=True,exist_ok=True)
    resumen=ruta/"resumen.json"
    formas=solidos(a.salida,destino,a.h,a.gmsh)
    estados=extraer_casos(a.salida)
    casos=leer(resumen)["casos"] if resumen.is_file() else {}
    for id_caso in (a.casos or estados):
        casos[id_caso]=ensamblar(a.salida,ruta,formas,*estados[id_caso],id_caso)
        inf=casos[id_caso]
        print(id_caso,inf["t_s"],inf["u_TCP_norma_mm"],inf["rama_critica"],inf["residuo_equilibrio_N"],flush=True)
        resumen.write_text(json.dumps(dict(sha256_cad=sha(a.salida/"AETHER-R07.FCStd"),casos=casos,h_mm=a.h),indent=2)+"\n")


if __name__=="__main__":
    main()
