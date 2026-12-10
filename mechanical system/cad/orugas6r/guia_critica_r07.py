"""Cotejo sólido de las guías PI051 y PI052 mediante Gmsh y CalculiX."""

import argparse
import csv
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from cad.orugas6r.solidos_criticos_r07 import (
    cadena_lote, ejecutar_ccx, escribir_amplitud, escribir_nset, extraer_reacciones,
    frecuencias_modal, guardar_json, huella, leer, leer_serie_modal, tabla,
)
from cad.fase7.fem import leer_resultados, von_mises


def cargas_guias(F, M, p, lado, guia):
    """Traslada F/M del TCP a la guía y reparte el esfuerzo entre dos secciones."""
    y,z = p["semiluz_mordaza_mm"],p["z_guia_mm"]
    Mloc = 1000*M-np.cross([p["x_guia_relativo_tcp_mm"],lado*y,0.],F)
    fuerzas = np.column_stack([F[:,0]/2+guia*Mloc[:,1]/(2*z),F[:,2]/2])
    brazo = p["brazo_carga_casquillo_mm"]
    par = Mloc[:,[2,0]]*np.array([1.,-1.])/2
    f1 = fuerzas/2+lado*par/brazo
    f2 = fuerzas/2-lado*par/brazo
    a,b = p["apoyo_guia_interior_mm"],p["apoyo_guia_exterior_mm"]
    u1,u2 = y-brazo/2,y+brazo/2
    ra = -((b-u1)*f1+(b-u2)*f2)/(b-a)
    rb = -fuerzas-ra
    mmax = np.linalg.norm(np.stack([ra*(u1-a),ra*(u2-a)+f1*(u2-u1)]),axis=2).max(axis=0)
    vmax = np.linalg.norm(np.stack([ra,ra+f1,rb]),axis=2).max(axis=0)
    d = p["guia_d_mm"]
    s = np.hypot(mmax/(math.pi*d**3/32),math.sqrt(3)*4*vmax/(3*math.pi*d**2/4))
    return np.stack([f1,f2],axis=1),s


def seleccionar(origen,datos,p):
    guias = {"PI051": -1,"PI052": 1}
    elegidos = {guia: {"estatica":None,"impacto":None} for guia in guias}
    impactos = {}
    n = {"estatica":0,"impacto":0}

    def evaluar(tipo,nombre,t,q,F,M):
        n[tipo] += len(t)
        for codigo,g in guias.items():
            for lado in (-1,1):
                cargas,sigma = cargas_guias(F,M,p,lado,g)
                i=int(np.argmax(sigma))
                prev=elegidos[codigo][tipo]
                if prev is None or sigma[i]>prev["indicador_MPa"]:
                    elegidos[codigo][tipo]=dict(caso=nombre,t_s=float(t[i]),q_rad=q[i].tolist(),
                                              lado=lado,F1_xz_N=cargas[i,0].tolist(),F2_xz_N=cargas[i,1].tolist(),
                                              indicador_MPa=float(sigma[i]))
                if tipo=="impacto":
                    impactos[nombre][codigo,lado]=t,cargas

    portacarga = datos["cuerpos"]["Carga"]
    for nombre in ("control_nominal","control_orientacion","control_par_externo_j2"):
        s=tabla(origen/f"{nombre}_r07.csv")
        q=np.column_stack([s[f"q{i}_rad"] for i in range(1,7)])
        _,r=cadena_lote(q,datos)
        F=-portacarga["masa"]*9.80665*r[:,5,2,:]
        M=np.cross(portacarga["com"],F)
        evaluar("estatica",nombre,s["t_s"],q,F,M)
    trazas=sorted((origen/"simulaciones_criticas"/"impacto").glob("impacto_*_r07.csv"))
    if not trazas:
        raise ValueError("Faltan los estados articulares registrados durante el corte")
    for archivo in trazas:
        t=tabla(archivo)
        q=np.column_stack([t[f"q{i}_rad"] for i in range(1,7)])
        F=np.column_stack([t[f"F{e}_N"] for e in "xyz"])
        M=np.column_stack([t[f"M{e}_Nm"] for e in "xyz"])
        impactos[archivo.stem]={}
        evaluar("impacto",archivo.stem,t["t_s"],q,F,M)
        if "U_guia" in t.dtype.names:
            sigma=np.stack([cargas_guias(F,M,p,l,g)[1] for l in (-1,1) for g in (-1,1)]).max(axis=0)
            limite = leer(origen, "geometria_impacto_r07.json")["interfaz"]["guia_fluencia_MPa"]
            np.testing.assert_allclose(sigma/limite*p["factor_fluencia"],t["U_guia"],atol=1e-9)
    return elegidos,impactos,n


def crear_malla(carpeta,gmsh,p,h):
    carpeta.mkdir(parents=True,exist_ok=True)
    a,b=p["apoyo_guia_interior_mm"],p["apoyo_guia_exterior_mm"]
    y,bz=p["semiluz_mordaza_mm"],p["brazo_carga_casquillo_mm"]
    secciones=[a,y-bz/2,y+bz/2,b]
    geo=carpeta/"guia.geo"
    contenido=['SetFactory("OpenCASCADE");']
    for i,(x,xf) in enumerate(zip(secciones[:-1],secciones[1:]),1):
        contenido.append(f"Cylinder({i})={{0,{x},0,0,{xf-x},0,{p['guia_d_mm']/2}}};")
    contenido.extend(("Coherence;","Mesh.ElementOrder = 2;"))
    geo.write_text("\n".join(contenido)+"\n",encoding="utf-8")
    with (carpeta/"gmsh.log").open("w") as f:
        subprocess.run([str(gmsh),"guia.geo","-3","-format","inp","-clmin",str(h),"-clmax",str(h),
                        "-clscale","1","-nt","1","-o","malla.inp"],cwd=carpeta,stdout=f,stderr=subprocess.STDOUT,
                       check=True)
    nodos,elems={},{}
    tipo=None
    for linea in (carpeta/"malla.inp").read_text().splitlines():
        if linea.startswith("*"):
            tipo="n" if linea=="*NODE" else ("e" if "type=C3D10," in linea else None)
        elif linea.strip() and tipo:
            fila=linea.split(",")
            if tipo=="n":
                nodos[int(fila[0])]=np.array([float(a) for a in fila[1:]])
            else:
                elems[int(fila[0])]=list(map(int,fila[1:]))
    if not elems:
        raise ValueError("La malla de Gmsh no contiene C3D10")
    nodos={n:nodos[n] for n in {i for el in elems.values() for i in el}}
    return nodos,elems,secciones


def distribuir(nodos,elems,y):
    caras = ((0,1,2,4,5,6),(0,1,3,4,8,7),(0,2,3,6,9,7),(1,2,3,5,9,8))
    seccion={n for n,p in nodos.items() if abs(p[1]-y)<1e-7}
    integradas=set()
    pesos={}
    for e in elems.values():
        for i,j,k,m,n,p in caras:
            if e[i] not in seccion or e[j] not in seccion or e[k] not in seccion:
                continue
            vertices=tuple(sorted((e[i],e[j],e[k])))
            if vertices in integradas:
                continue
            integradas.add(vertices)
            a,b,c=[nodos[e[x]] for x in (i,j,k)]
            area=np.linalg.norm(np.cross(b-a,c-a))/2
            for x in (m,n,p):
                pesos[e[x]]=pesos.get(e[x],0.)+area/3
    arr = np.array(list(pesos.values()))
    arr/=arr.sum()
    return list(pesos),arr


def escribir_modelo(f,nodos,elems,apoyo,carga,material):
    f.write("*HEADING\nAETHER R07. Guia bilateral.\n*NODE\n")
    for i,p in nodos.items():
        f.write(f"{i},"+",".join(f"{x:.12g}" for x in p)+"\n")
    f.write("*ELEMENT,TYPE=C3D10,ELSET=GUIA\n")
    for i,e in elems.items():
        f.write(f"{i},"+",".join(map(str,e))+"\n")
    escribir_nset(f,"APOYO",apoyo)
    escribir_nset(f,"CARGA",carga)
    f.write(f"*MATERIAL,NAME=SS440C\n*ELASTIC\n{material['E_guia_MPa']:.12g},0.28\n*DENSITY\n7.7e-9\n")
    f.write("*SOLID SECTION,ELSET=GUIA,MATERIAL=SS440C\n*BOUNDARY\nAPOYO,1,1,0.\nAPOYO,3,3,0.\n")
    f.write(f"{apoyo[0]},2,2,0.\n")


def nodos_de_carga(nodos,elems,secciones):
    a,u1,u2,b=secciones
    apoyo=sorted(n for n,xyz in nodos.items() if min(abs(xyz[1]-a),abs(xyz[1]-b))<1e-7)
    zonas=[distribuir(nodos,elems,y) for y in (u1,u2)]
    posiciones={e:float(np.mean([nodos[i][1] for i in v[:4]])) for e,v in elems.items()}
    interior={e for e,y in posiciones.items() if a+2<y<b-2 and min(abs(y-u1),abs(y-u2))>.35}
    return apoyo,zonas,posiciones,interior


def resolver_estatico(carpeta,ccx,nodos,elems,secciones,caso,material):
    apoyo,zonas,posiciones,interior=nodos_de_carga(nodos,elems,secciones)
    examinados=sorted({n for ids,_ in zonas for n in ids})
    fuerzas=np.array([caso["F1_xz_N"],caso["F2_xz_N"]])
    momento_cargas=np.zeros(3)
    centro=np.array([0.,secciones[0],0.])
    with (carpeta/"caso.inp").open("w") as f:
        escribir_modelo(f,nodos,elems,apoyo,examinados,material)
        f.write("*STEP\n*STATIC\n*CLOAD\n")
        for zona,(ids,pesos) in enumerate(zonas):
            for id_,p in zip(ids,pesos):
                valores=p*fuerzas[zona]
                momento_cargas+=np.cross(nodos[id_]-centro,[valores[0],0.,valores[1]])
                for d,v in zip((1,3),valores):
                    f.write(f"{id_},{d},{v:.12g}\n")
        f.write("*NODE PRINT,NSET=CARGA\nU\n*NODE PRINT,NSET=APOYO\nRF\n*EL PRINT,ELSET=GUIA\nS\n*END STEP\n")
    ejecutar_ccx(ccx,carpeta)
    dat=carpeta/"caso.dat"
    res=leer_resultados(dat)
    rf=np.array([v for v in extraer_reacciones(dat).values()])
    puntos=np.array([nodos[i]-centro for i in extraer_reacciones(dat)])
    suma_f=rf.sum(axis=0)[[0,2]]+fuerzas.sum(axis=0)
    suma_m=np.cross(puntos,rf).sum(axis=0)+momento_cargas
    assert np.linalg.norm(suma_f)<2e-3 and np.linalg.norm(suma_m)<1
    s=max((von_mises(s),e) for e,s in res["s"] if e in interior)
    vmax=max(von_mises(s) for _,s in res["s"])
    umax=max(np.linalg.norm(res["u"][n]) for n in examinados)
    x={}
    for e,sigma in res["s"]:
        bin_=round(posiciones[e]-secciones[0],0)
        x[bin_]=max(von_mises(sigma),x.get(bin_,0.))
    with (carpeta/"tension_axial.csv").open("w",newline="") as f:
        c=csv.writer(f)
        c.writerow(["posicion_mm","von_mises_MPa"])
        c.writerows(sorted(x.items()))
    return dict(sigma_interior_MPa=s[0],elemento_interior=s[1],sigma_max_MPa=vmax,
                desplazamiento_maximo_mm=umax,elementos=len(elems),nodos=len(nodos),
                equilibrio_N=float(np.linalg.norm(suma_f)),equilibrio_Nm=float(np.linalg.norm(suma_m)/1000))


def resolver_modal(carpeta,ccx,nodos,elems,secciones,historia,modos,dt,critico,material,t_pico):
    carpeta.mkdir(parents=True,exist_ok=True)
    apoyo,zonas,_,_=nodos_de_carga(nodos,elems,secciones)
    sondas=sorted({min(ids,key=lambda n:(nodos[n][0]-5)**2+nodos[n][2]**2) for ids,_ in zonas})
    t_base,fuerza=historia
    inicio,final=t_pico-.003,t_pico+.004
    real=inicio+np.arange(round((final-inicio)/dt)+1)*dt
    ramp=.003
    previo=np.arange(round(ramp/dt))*dt
    t=np.r_[previo,ramp+real-inicio]
    g=np.column_stack([np.interp(real,t_base,v) for v in fuerza.reshape(-1,4).T])
    g=np.concatenate([((1-np.cos(np.pi*previo/ramp))/2)[:,None]*g[0],g])
    with (carpeta/"caso.inp").open("w") as f:
        escribir_modelo(f,nodos,elems,apoyo,sondas,material)
        f.write(f"*ELSET,ELSET=CRITICO\n{critico}\n")
        for j,v in enumerate(g.T,1):
            escribir_amplitud(f,f"FUERZA{j}",t,v)
        f.write(f"*STEP\n*FREQUENCY,STORAGE=YES\n{modos}\n*CLOAD\n")
        for ids,_ in zonas:
            for n in ids:
                for e in (1,3):
                    f.write(f"{n},{e},0.\n")
        f.write(f"*END STEP\n*STEP,INC={len(t)+10}\n*MODAL DYNAMIC\n{dt:.9g},{t[-1]:.9g}\n")
        f.write(f"*MODAL DAMPING\n1,{modos},0.02\n")
        for z,(ids,pesos) in enumerate(zonas):
            for j,e in enumerate((1,3),1):
                f.write(f"*CLOAD,AMPLITUDE=FUERZA{2*z+j}\n")
                for n,p in zip(ids,pesos):
                    if abs(p)>1e-13:
                        f.write(f"{n},{e},{p:.12g}\n")
        f.write("*NODE PRINT,NSET=CARGA\nU\n*EL PRINT,ELSET=CRITICO\nS\n*END STEP\n")
    ejecutar_ccx(ccx,carpeta)
    dat=carpeta/"caso.dat"
    filas=[]
    for tiempo,u,s in leer_serie_modal(dat):
        fp=inicio+tiempo-ramp
        if fp>=inicio-dt/2:
            filas.append((fp,np.linalg.norm(u,axis=1).max(),max(von_mises(v) for v in s)))
    with (carpeta/"respuesta.csv").open("w",newline="") as f:
        salida=csv.writer(f)
        salida.writerow(["t_s","u_mm","sigma_MPa"])
        salida.writerows(filas)
    a=max(filas,key=lambda fila:fila[1])
    b=max(filas,key=lambda fila:fila[2])
    return dict(modos=modos,paso_s=dt,frecuencias_Hz=frecuencias_modal(dat,modos),
                desplazamiento_max_mm=dict(t_s=a[0],valor=float(a[1])),
                sigma_elemento_max_MPa=dict(t_s=b[0],valor=float(b[2])),
                archivo_respuesta=str((carpeta/"respuesta.csv").relative_to(carpeta.parents[2])))


def ejecutar(origen,salida,gmsh,ccx,piloto):
    os.environ["AETHER_CONFIG_CAD"]=str(origen/"configuracion_cad.json")
    datos=leer(origen,"propiedades_r07.json")
    material=leer(origen,"geometria_impacto_r07.json")["interfaz"]
    p=material["verificacion_direccional"]
    casos,historias,conteos=seleccionar(origen,datos,p)
    salida.mkdir(parents=True,exist_ok=True)
    res={}
    for codigo,d in casos.items():
        res[codigo]={}
        for tipo,c in d.items():
            resultados=[]
            for h in ([2.8] if piloto else [2.8,1.85]):
                sub=salida/codigo/tipo/f"h_{h:g}"
                nodos,elems,secciones=crear_malla(sub,gmsh,p,h)
                r=resolver_estatico(sub,ccx,nodos,elems,secciones,c,material)
                resultados.append(dict(h_mm=h,**r))
                print(codigo,tipo,h,r,flush=True)
            res[codigo][tipo]={**c,"mallas":resultados}
        c=d["impacto"]
        sub=salida/codigo/"impacto"/"h_2.8"
        nodos,elems,secciones=crear_malla(sub,gmsh,p,2.8)
        valor=res[codigo]["impacto"]["mallas"][0]["elemento_interior"]
        h=historias[c["caso"]][codigo,c["lado"]]
        res[codigo]["transitorio"]=dict(caso=c["caso"],niveles=[
            resolver_modal(salida/codigo/"transitorio"/tag,ccx,nodos,elems,secciones,h,
                           modos,dt,valor,material,c["t_s"])
            for tag,modos,dt in (("convencional",10,.00002),("refinado",16,.00001))
        ])
        print(codigo,"transitorio",res[codigo]["transitorio"]["niveles"][-1]["sigma_elemento_max_MPa"],flush=True)
        if piloto:
            break
    guardar_json(salida/"resumen_guias_r07.json",dict(sha256_cad=huella(origen/"AETHER-R07.FCStd"),muestras=conteos,
                 luz_mm=p["apoyo_guia_exterior_mm"]-p["apoyo_guia_interior_mm"],diametro_mm=p["guia_d_mm"],
                 material="440C",fluencia_MPa=material["guia_fluencia_MPa"],guias=res))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("origen",type=Path,nargs="?",default=ROOT/"build/retencion_r07")
    parser.add_argument("--salida",type=Path)
    parser.add_argument("--gmsh",type=Path,required=True)
    parser.add_argument("--ccx",type=Path,required=True)
    parser.add_argument("--piloto",action="store_true")
    a=parser.parse_args()
    p=a.origen.resolve()
    ejecutar(p,a.salida or p/"simulaciones_criticas"/"guias",a.gmsh.resolve(),a.ccx.resolve(),a.piloto)
