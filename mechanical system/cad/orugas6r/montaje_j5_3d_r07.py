"""Subconjunto J5 de sólidos 3D con contacto unilateral del rodamiento."""

import argparse
import json
import os
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import minimize, root
from scipy.sparse import block_diag, csr_matrix
from scipy.sparse.linalg import splu

sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from cad.orugas6r.elasticidad_3d_r07 import Solido, mallar, torsor, guardar_campo


def leer(ruta):
    return json.loads(ruta.read_text(encoding="utf-8"))


def promedio(puntos, centro, cand, n=14):
    g = cand[np.argsort(np.linalg.norm(puntos[cand]-centro,axis=1))[:n]]
    if len(g)<3:
        raise ValueError(f"No hay nodos cerca de {centro}")
    return g, np.full(len(g),1/len(g))


def operador(solido, ids, centro, offset, total):
    if len(ids)>36:
        # Muestra distribuida por distancia para evaluar el movimiento rígido medio.
        p=solido.puntos[ids]
        dist=np.linalg.norm(p-centro,axis=1)
        elegido=[]
        for _ in range(36):
            j=int(dist.argmax())
            elegido.append(j)
            dist=np.minimum(dist,np.linalg.norm(p-p[j],axis=1))
        ids=ids[elegido]
    r=solido.puntos[ids]-centro
    x,y,z=r.T
    zeros=np.zeros((len(ids),))
    skew=np.array([[zeros,z,-y],[-z,zeros,x],[y,-x,zeros]]).transpose(2,0,1)
    d=np.concatenate([np.tile(np.eye(3),(len(ids),1,1)),skew],axis=2).reshape(-1,6)
    v=np.zeros((6,total))
    pos=offset+(3*ids[:,None]+np.arange(3)).ravel()
    v[:,pos] = np.linalg.pinv(d)
    return v


def seleccionar(s, predicado):
    x,y,z=s.puntos.T
    return np.flatnonzero(predicado(x,y,z))


def aplicar(s, fuerza, momento, origen, ids, f):
    f.reshape(-1,3)[ids] += torsor(s.puntos[ids],fuerza,momento,origen)


def contacto(w0,G,gap,k):
    if not k:
        return np.zeros_like(w0)
    # Energía complementaria convexa con Q >= 0 y ley de Hertz.
    def energia(q):
        elasticidad=np.maximum(q,0.)**(2/3)/k**(2/3)
        f=G@q+gap-w0
        return .5*q@G@q+(gap-w0)@q+.6*q@elasticidad, f+elasticidad
    q=minimize(energia,np.zeros_like(w0),jac=True,method="L-BFGS-B",
               bounds=[(0.,None)]*len(w0),options={"gtol":1e-11,"ftol":1e-15,"maxiter":1000}).x
    activa=q>1e-5
    if np.any(activa):
        sub=G[np.ix_(activa,activa)]
        d=w0[activa]-gap
        q[activa]=root(lambda z: sub@z+np.maximum(z,0.)**(2/3)/k**(2/3)-d,q[activa],tol=1e-10).x
    residuo=np.max(np.abs(q-k*np.maximum(w0-G@q-gap,0.)**1.5))
    if residuo>2e-4 or q.min()<-1e-6:
        raise ArithmeticError(f"Residuos Hertz {residuo:.4g} N, mínimo {q.min():.4g} N")
    return q


def resolver(salida, destino, h, gmsh, solo_piloto, nivel, ajuste_catalogo=False, radio=None, distribuir=False,
             h_eje=None):
    fichas=leer(destino/"cad/geometria_brazo_3d_r07.json")
    subconj=leer(salida/"simulaciones_criticas/subconjuntos/resumen_subconjuntos_r07.json")
    assert fichas["sha256_cad"]==subconj["sha256_cad"]
    de=(("AR22",205000.,.30,h_eje or h*.83),("AR20",69000.,.33,h))
    solidos={}
    matrices=[]
    for codigo,E,nu,he in de:
        ruta=destino/"cad"/f"{codigo}.step"
        if radio is not None and codigo=="AR22":
            ruta=destino.parent/"revision/cad"/f"AR22_completo_{radio:.2f}.brep"
        p,e=mallar(ruta,destino/f"malla_{nivel}_{codigo}",he,gmsh)
        if len(e)>25500:
            raise ArithmeticError(f"{codigo}: {len(e)} elementos exceden el piloto de contacto")
        s=Solido(p,e,E,nu)
        k,v=s.rigidez()
        np.testing.assert_allclose(sum(v),fichas["piezas"][codigo]["volumen_mm3"],rtol=.025)
        matrices.append(k)
        solidos[codigo]=s
        print(codigo,len(p),len(e),flush=True)
    s,b=solidos.values()
    nS=3*len(s.puntos)
    total=nS+3*len(b.puntos)
    K=block_diag(matrices,format="csr")
    usados=np.unique(np.r_[(3*s.elems.ravel()[:,None]+np.arange(3)).ravel(),
                          nS+(3*b.elems.ravel()[:,None]+np.arange(3)).ravel()])
    fija=seleccionar(b,lambda x,y,z: x<b.puntos[:,0].min()+.025)
    mp=seleccionar(s,lambda x,y,z: y<-35.97)
    port=seleccionar(b,lambda x,y,z: (y<-29)&(abs(x-88)<12)&(abs(z)<14))
    sp=seleccionar(s,lambda x,y,z: (abs(y-30.5)<2.05)&(abs(np.hypot(x,z)-7.5)<.16))
    bp=seleccionar(b,lambda x,y,z: (abs(y-30.5)<2.35)&(abs(np.hypot(x-88,z)-10.5)<.22))
    freno=seleccionar(s,lambda x,y,z: (y>38.9)&(x>4.7)&(abs(z)<3))
    base_freno=seleccionar(b,lambda x,y,z: (y>36.)&(abs(x-88)<25))
    cubo=seleccionar(s,lambda x,y,z: (abs(y)<15.99)&(abs(np.hypot(x,z)-9)<.12))
    print("nodos de interfaz",*[len(v) for v in (fija,mp,port,sp,bp,freno,base_freno,cubo)],flush=True)
    assert min(map(len,(fija,mp,port,sp,bp,freno,base_freno,cubo)))>=6
    motor=operador(s,mp,[0,-36,0],0,total)-operador(b,port,[88,-36,0],nS,total)
    tors=operador(s,freno,[0,42.7,0],0,total)-operador(b,base_freno,[88,42.7,0],nS,total)
    if distribuir:
        from cad.orugas6r.convergencia_chavetero_r07 import par_unitario
        tors[4,:nS]=0.
        tors[4,2:nS:3]=par_unitario(s.puntos,s.elems)
    # Direcciones reales de las bolas del CAD, referidas al centro del eje.
    B=[]
    direcciones=[]
    centros=[]
    for i in range(8):
        centro=np.array(fichas["piezas"][f"AB5CB{i+1:02d}"]["centro_mm"])
        direccion=centro-[88,30.5,0]
        direccion[1]=0
        direccion/=np.linalg.norm(direccion)
        a,wa=promedio(s.puntos,np.array([0,30.5,0])+7.5*direccion,sp,6)
        j,wb=promedio(b.puntos,np.array([88,30.5,0])+10.5*direccion,bp,6)
        row=np.zeros(total)
        row[(3*a[:,None]+np.arange(3)).ravel()]=(wa[:,None]*direccion).ravel()
        row[nS+(3*j[:,None]+np.arange(3)).ravel()]=(-wb[:,None]*direccion).ravel()
        B.append(row)
        direcciones.append(direccion)
        centros.append(centro)
    B=np.array(B)
    C = csr_matrix(B)
    libres=np.setdiff1d(usados,nS+(3*fija[:,None]+np.arange(3)).ravel())
    hertz = 52000.  # N/mm^(3/2), dos contactos en serie. Curvatura efectiva asumida.
    elasticidad = np.array([70000.,90000.,70000.,1.5e6,0.,1.5e6])
    fijacion_axial = (
        seleccionar(s,lambda x,y,z: (abs(y-28)<.03)&(np.hypot(x,z)>7.45)),
        seleccionar(s,lambda x,y,z: (abs(y-37.2)<1.0)&(abs(np.hypot(x,z)-7.5)<.17)),
    )
    casos={}
    factorizaciones={}
    from cad.orugas6r.eje_critico_r07 import cargar_caso
    for regimen in ("estatica","movimiento","impacto"):
        if solo_piloto and regimen!="impacto": continue
        r=subconj["ejes_brazo"][regimen]["J5"]
        F,M=cargar_caso(salida,regimen,r)
        escenarios=[("ajuste_nominal",.006,60.,1.)]
        if regimen=="impacto":
            escenarios=[("apoyo_despejado",.006,0.,1.),("ajuste_nominal",.006,60.,1.),
                        ("interferencia",-.005,120.,1.),("motor_mas_rigido",.006,60.,4.),
                        ("sin_rodam",.006,60.,1.)]
            if solo_piloto:
                escenarios=[("ajuste_nominal",.006,60.,1.),("apriete_alto",.006,120.,1.)]
            if ajuste_catalogo:
                # Juego diametral CN, interferencia k5 y holgura del alojamiento H7, en µm.
                limites = (("cerrado", 3.,17.,0.),("central",10.5,9.,15.),("abierto",18.,1.,30.))
                escenarios = [(nombre, (cn-7.5/8.22*interferencia+holgura)*.0005, 60., 1.)
                              for nombre,cn,interferencia,holgura in limites]
        for nombre,gap,precarga,coef in escenarios:
            k_m=elasticidad.copy()
            k_m[[0,2,3,5]]*=coef
            corte=regimen=="impacto"
            if not corte:
                k_m[4]=1.5e6
            Mapa=csr_matrix(motor)
            A=K+Mapa.T@Mapa.multiply(k_m[:,None])
            if corte:
                fila=csr_matrix(tors[4:5])
                A += 1.5e6*(fila.T@fila)
            id_k=(corte,coef)
            if id_k not in factorizaciones:
                lu=splu(A[libres,:][:,libres].tocsc())
                mat=B[:,libres]
                flexible=lu.solve(mat.T.copy())
                factorizaciones[id_k]=(lu,flexible,mat@flexible)
                if len(factorizaciones)>1:
                    viejo=next(iter(factorizaciones))
                    del factorizaciones[viejo]
            lu,flexible,G=factorizaciones[id_k]
            Fglobal=np.zeros(total)
            aplicar(s,F,M*1000,[0.,0.,0.],cubo,Fglobal[:nS])
            if precarga:
                for j,ids in enumerate(fijacion_axial):
                    if len(ids)<3:
                        raise ValueError("No hay nodos para la compresión del aro interior")
                    f_ax=[0.,precarga*(1-2*j),0.]
                    aplicar(s,f_ax,[0.,0.,0.],[0.,[28,37.2][j],0.],ids,Fglobal[:nS])
            if corte:
                # El paquete de muelles cierra localmente el freno, fuera del camino axial del rodamiento.
                for y,radio_anular,signo in ((38.5,20.,1.),(36.2,24.,-1.)):
                    local=seleccionar(b,lambda x,yy,z: (abs(yy-y)<1.5)&(abs(np.hypot(x-88,z)-radio_anular)<4.))
                    if len(local)>=6:
                        aplicar(b,[0.,signo*360.,0.],[0.,0.,0.],[88.,y,0.],local,Fglobal[nS:])
            activo=0. if nombre=="sin_rodam" else hertz
            mat=B[:,libres]
            u0=lu.solve(Fglobal[libres])
            # Equilibrio de ocho ramas con apertura: w = B K^-1(f-B^T Q).
            w0=mat@u0
            q=contacto(w0,G,gap,activo)
            u=np.zeros(total)
            u[libres]=u0-flexible@q
            r_s=(A@u+C.T@q-Fglobal)
            residuo=float(np.max(np.abs(r_s[libres])))
            assert residuo<1e-4
            R=-q@np.array(direcciones)
            r_m=-k_m*(motor@u)
            clave=f"{regimen}_{nombre}"
            carpeta=destino/(clave if nivel=="nominal" else nivel+"_"+clave)
            carpeta.mkdir(exist_ok=True)
            campos={}
            for codigo,sub,des in ((s, "AR22", u[:nS]),(b,"AR20",u[nS:])):
                sigma=codigo.tensiones(des)
                guardar_campo(carpeta/f"{sub}.npz",codigo,des,sigma)
                campos[sub]=dict(sigma_max_MPa=float(sigma.max()),sigma_p995_MPa=float(np.percentile(sigma,99.5)),
                                 u_max_mm=float(np.linalg.norm(des.reshape(-1,3),axis=1).max()))
                if sub=="AR22":
                    c=codigo.puntos[codigo.elems[:,:4]].mean(axis=1)
                    zona=(c[:,0]>4.4)&(c[:,1]>38.65)&(c[:,1]<46.65)&(abs(c[:,2])<3.1)
                    campos[sub]["chavetero_max_MPa"]=float(max(sigma[zona]))
                    campos[sub]["posicion_pico_mm"]=c[int(sigma.argmax())].tolist()
            casos[clave]=dict(regimen=regimen,caso=r["caso"],t_s=r["t_s"],q_deg=r["q_deg"],
                              gap_mm=gap,precarga_aro_N=precarga,rigidez_motor_coef=coef,
                              fuerzas_bolas_N=q.tolist(),fuerza_rodamiento_N=R.tolist(),reaccion_motor=r_m.tolist(),
                              fuerza_externa_N=F.tolist(),momento_externo_Nm=M.tolist(),campos=campos,
                              residuo_N=residuo,friccion_capacidad_freno_Nm=7.02,
                              compresion_freno_N=360. if corte else 0.)
            print(clave,campos,"rodamiento",R,"bolas",q,flush=True)
    salida_json=dict(sha256_cad=fichas["sha256_cad"],talla_mm=h,radio_chavetero_mm=radio,coeficiente_Hertz_N_mm32=hertz,
                     talla_eje_mm=h_eje or h*.83,
                     traccion_flanco_distribuida=distribuir,
                     centros_bolas_mm=np.array(centros).tolist(),planos_carga_mm={"motor":-36,"rodamiento":30.5,"freno":42.7},
                     nodos={k:len(p.puntos) for k,p in solidos.items()}, elementos={k:len(p.elems) for k,p in solidos.items()},casos=casos)
    nombre="resumen_j5_3d.json" if nivel=="nominal" else f"resumen_j5_{nivel}_3d.json"
    (destino/nombre).write_text(json.dumps(salida_json,indent=2)+"\n",encoding="utf-8")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--gmsh",default="gmsh")
    p.add_argument("--h",type=float,default=4.8)
    p.add_argument("--h-eje",type=float)
    p.add_argument("--piloto",action="store_true")
    p.add_argument("--nivel",default="nominal")
    p.add_argument("--ajuste-catalogo",action="store_true")
    p.add_argument("--radio",type=float)
    p.add_argument("--distribuir-par",action="store_true")
    a=p.parse_args()
    s=a.salida.resolve()
    os.environ["AETHER_CONFIG_CAD"]=str(s/"configuracion_cad.json")
    resolver(s,s/"volumen3d/j5",a.h,a.gmsh,a.piloto or a.ajuste_catalogo,a.nivel,a.ajuste_catalogo,a.radio,
             a.distribuir_par,a.h_eje)


if __name__=="__main__":
    main()
