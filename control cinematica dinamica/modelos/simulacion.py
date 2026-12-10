"""Cinemática 6R, dinámica inversa y balance de apoyo de AETHER R02."""

import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from cad.orugas6r.geometria import CONFIG, HUELLA_CONFIG, postura_mesa, postura_preparacion


def cruz(v):
    x,y,z=v
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])


def cadena(q,datos):
    p=np.zeros(3)
    r=np.eye(3)
    posiciones,rotaciones,ejes=[],[],[]
    for angulo,j in zip(q,datos["juntas"]):
        eje=np.asarray(j["eje"])
        p=p+r@j["desplazamiento_m"]
        ejes.append(r@eje)
        a=cruz(eje)
        r=r@(np.eye(3)+np.sin(angulo)*a+(1-np.cos(angulo))*(a@a))
        posiciones.append(p)
        rotaciones.append(r)
    return posiciones,rotaciones,ejes


def herramienta(q,datos):
    p,r,ejes=cadena(q,datos)
    return p[-1]+r[-1][:,0]*datos["tcp_m"],r[-1]


def tabla_dh(datos):
    """Denavit–Hartenberg clásico. T = Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    offsets=np.array([j["desplazamiento_m"] for j in datos["juntas"]])
    base=np.eye(4)
    base[:3,3]=offsets[0]
    herramienta=np.eye(4)
    herramienta[:3,:3]=np.array([[0,0,1],[0,-1,0],[1,0,0]])
    return {
        "a_m":[0.,offsets[2,0],0.,0.,0.,0.],
        "d_m":[offsets[1,2],0.,0.,offsets[3,0]+offsets[4,0],0.,offsets[5,0]+datos["tcp_m"]],
        "alpha_rad":[np.pi/2,0.,np.pi/2,-np.pi/2,np.pi/2,0.],
        "theta_offset_rad":[0.,0.,np.pi/2,0.,0.,0.],
        "base":base.tolist(),"herramienta":herramienta.tolist(),
    }


def herramienta_dh(q,datos):
    tabla=tabla_dh(datos)
    T=np.asarray(tabla["base"])
    for ang,desfase,a,d,alfa in zip(q,tabla["theta_offset_rad"],tabla["a_m"],tabla["d_m"],tabla["alpha_rad"]):
        c,s=np.cos(ang+desfase),np.sin(ang+desfase)
        ca,sa=np.cos(alfa),np.sin(alfa)
        T=T@np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],
                      [0.,sa,ca,d],[0.,0.,0.,1.]])
    T=T@tabla["herramienta"]
    return T[:3,3],T[:3,:3]


def jacobiano_punto(punto,pos,ejes,ultimo):
    J=np.zeros((6,6),dtype=np.result_type(punto))
    for i in range(ultimo+1):
        J[:3,i]=np.cross(ejes[i],punto-pos[i])
        J[3:,i]=ejes[i]
    return J


def cuerpos_dinamicos(q,datos):
    """Carga y sexto grupo comparten marco cinemático con orígenes distintos."""
    p,r,ejes=cadena(q,datos)
    for i,junta in enumerate(datos["juntas"]):
        cuerpo=datos["cuerpos"][junta["nombre"]]
        yield i,cuerpo,np.asarray(cuerpo["com"]),p,r,ejes
    carga=datos["cuerpos"]["Carga"]
    yield 5,carga,np.asarray(carga["com"])+[datos["tcp_m"],0,0],p,r,ejes


def masa_y_gravedad(q,datos):
    M=np.zeros((6,6),dtype=np.result_type(q))
    G=np.zeros(6,dtype=M.dtype)
    for i,g,local,p,r,ejes in cuerpos_dinamicos(q,datos):
        c=p[i]+r[i]@local
        J=jacobiano_punto(c,p,ejes,i)
        I=r[i]@g["inercia"]@r[i].T
        M+=g["masa"]*J[:3].T@J[:3]+J[3:].T@I@J[3:]
        G+=9.80665*g["masa"]*J[2]
    return M,G


def lagrange(q,v,a,datos):
    m,g=masa_y_gravedad(q,datos)
    dM=[]
    for dire in np.eye(6):
        dM.append(masa_y_gravedad(q+1e-24j*dire,datos)[0].imag/1e-24)
    grad=np.array([v@di@v for di in dM])
    md=sum(d*vel for d,vel in zip(dM,v))
    return m@a+md@v-.5*grad+g


def newton_euler(q,v,a,datos,*,reacciones=None,momentos=None,gravedad=(0.,0.,9.80665)):
    p,r,ejes=cadena(q,datos)
    w=np.zeros((6,3))
    alfa=np.zeros((6,3))
    acel=np.zeros((6,3))
    for i in range(6):
        if i:
            d=p[i]-p[i-1]
            acel[i]=acel[i-1]+np.cross(alfa[i-1],d)+np.cross(w[i-1],np.cross(w[i-1],d))
            alfa[i]=alfa[i-1]+np.cross(w[i-1],ejes[i]*v[i])
            w[i]=w[i-1]
        w[i]+=ejes[i]*v[i]
        alfa[i]+=ejes[i]*a[i]
    f=np.zeros((6,3))
    m=np.zeros((6,3))
    for i,pieza,local,*_ in cuerpos_dinamicos(q,datos):
        rc=r[i]@local
        dc=acel[i]+np.cross(alfa[i],rc)+np.cross(w[i],np.cross(w[i],rc))
        fuerza=pieza["masa"]*(dc+np.asarray(gravedad))
        I=r[i]@pieza["inercia"]@r[i].T
        f[i]+=fuerza
        m[i]+=np.cross(rc,fuerza)+I@alfa[i]+np.cross(w[i],I@w[i])
    esfuerzo=np.empty(6)
    for i in range(5,-1,-1):
        if reacciones is not None:
            reacciones[i]=f[i]
        if momentos is not None:
            momentos[i]=m[i]
        esfuerzo[i]=ejes[i]@m[i]
        if i:
            m[i-1]+=m[i]+np.cross(p[i]-p[i-1],f[i])
            f[i-1]+=f[i]
    return esfuerzo,f[0],m[0]+np.cross(p[0],f[0])


def inversa(meta,orientacion,semilla,datos):
    def error(q):
        p,r=herramienta_dh(q,datos)
        return np.r_[p-meta,.35*Rotation.from_matrix(orientacion.T@r).as_rotvec()]
    limites=np.deg2rad(CONFIG["limites_deg"]).T
    r=least_squares(error,semilla,bounds=limites,xtol=1e-12,ftol=1e-12,gtol=1e-12)
    if np.linalg.norm(error(r.x))>1e-8:
        raise ValueError("La inversa 6R no alcanza la pose solicitada")
    return r.x


def construir_trayectoria(datos):
    orientacion=np.array([[0.,0.,1.],[0.,1.,0.],[-1.,0.,0.]])

    def vertical(z):
        return inversa(np.array([CONFIG.get("alcance_mesa_mm",700)/1000,0.,z/1000]),orientacion,
                       np.deg2rad(postura_mesa(z)),datos)

    intermedias=CONFIG.get("salida_estiba_deg",[])
    puntos=[np.deg2rad(CONFIG["estiba_deg"]),*(np.deg2rad(q) for q in intermedias),np.deg2rad(postura_preparacion()),
            vertical(865),vertical(780)]
    muestras=[]
    tiempo=0.
    for i,(a,b) in enumerate(zip(puntos,puntos[1:])):
        limite=CONFIG.get("velocidad_articular_r05_rad_s",.65)
        duracion=max(2.0,1.875*np.max(np.abs(b-a))/limite)
        for u in np.linspace(0,1,65)[int(i>0):]:
            progreso=10*u**3-15*u**4+6*u**5
            q=a+(b-a)*progreso
            if i==len(puntos)-2:
                q=vertical(865-85*progreso)
            muestras.append((tiempo+duracion*u,q))
        tiempo+=duracion
    return muestras


def ciclo_orientacion(datos,salida,serie):
    """Ciclo espacial de banco para excitar los ejes de orientación."""
    t=np.linspace(0,6,73)
    s=2*np.pi*t/6
    centro=np.deg2rad([0,89,-114,0,-65,0])
    amplitud=np.deg2rad([12,4,5,16,7,24])
    if serie.upper() == "R07":
        # En el banco, el puente fijo del freno J6 limita el giro positivo.
        centro[5]=np.deg2rad(-12)
        amplitud[5]=np.deg2rad(12)
    fase=np.array([0,.25,.55,.38,.6,.1])
    q=centro+amplitud*np.sin(s[:,None]+fase)
    velocidad=amplitud*(2*np.pi/6)*np.cos(s[:,None]+fase)
    aceleracion=-amplitud*(2*np.pi/6)**2*np.sin(s[:,None]+fase)
    filas=[]
    pares=[]
    for instante,pos,vel,ace in zip(t,q,velocidad,aceleracion):
        par,*_=newton_euler(pos,vel,ace,datos)
        tcp,_=herramienta_dh(pos,datos)
        pares.append(par)
        filas.append([instante,*pos,*vel,*ace,*par,*tcp])
    columnas=["t_s",*[f"q{i}_rad" for i in range(1,7)],*[f"qd{i}_rad_s" for i in range(1,7)],
              *[f"qdd{i}_rad_s2" for i in range(1,7)],*[f"tau{i}_Nm" for i in range(1,7)],
              "tcp_x_m","tcp_y_m","tcp_z_m"]
    with (salida/f"orientacion_{serie.lower()}.csv").open("w",newline="",encoding="utf-8") as f:
        csv.writer(f).writerows([columnas,*filas])
    return {"muestras":len(t),"pares_pico_Nm":np.max(np.abs(pares),axis=0).tolist(),
            "velocidades_pico_rpm":(np.max(np.abs(velocidad),axis=0)*30/np.pi).tolist()}

def verificar(salida,serie="R02"):
    cad=salida/f"AETHER-{serie}.FCStd"
    archivo=salida/f"propiedades_{serie.lower()}.json"
    ver=json.loads((salida/f"verificacion_{serie.lower()}.json").read_text())
    if (ver["sha256_cad"]!=sha256(cad.read_bytes()).hexdigest() or
            ver["sha256_propiedades"]!=sha256(archivo.read_bytes()).hexdigest() or
            ver["estiba_interferencias"] or ver["motores_y_equipos_fuera_de_reserva"] or
            any(ver["extraccion_rectilinea"].values()) or
            any(v["interferencias"] for v in ver["posturas"].values())):
        raise ValueError("Primero verifica el CAD de esta revisión.")
    datos=json.loads(archivo.read_text())
    if datos.get("configuracion_sha256",HUELLA_CONFIG)!=HUELLA_CONFIG:
        raise ValueError("La configuración CAD cambió. Regenera y verifica el ensamblaje.")
    ejemplo=np.deg2rad([17,79,-91,22,-54,31])
    objetivo,R=herramienta_dh(ejemplo,datos)
    restaurada=inversa(objetivo,R,ejemplo+0.07,datos)
    p,matrices,ejes=cadena(ejemplo,datos)
    J=jacobiano_punto(objetivo,p,ejes,5)
    J[3:]*=.40
    s=np.linalg.svd(J,compute_uv=False)
    assert s[-1]>1e-3
    margen_mm=CONFIG["dimensionamiento"]["margen_sustentacion_mm"]
    mtot=sum(c["masa"] for c in datos["cuerpos"].values())
    peso_base=datos["cuerpos"]["Base"]["masa"]*9.80665
    cbase=np.array(datos["cuerpos"]["Base"]["com"])
    apoyo=np.array(CONFIG.get("maniobra_r04",{}).get(
        "semi_apoyo_m",[.122,datos["ejes_oruga"]["via_m"]/2]))
    semillas=np.random.default_rng(702)
    residual=0.
    residuo_dh=0.
    rangos=np.deg2rad(CONFIG["limites_deg"])
    for _ in range(16):
        q=semillas.uniform(*rangos.T)
        v,a=semillas.uniform(-.8,.8,(2,6))
        directa_dh=herramienta_dh(q,datos)
        directa_cadena=herramienta(q,datos)
        residuo_dh=max(residuo_dh,*[np.max(np.abs(a-b)) for a,b in zip(directa_dh,directa_cadena)])
        ref=lagrange(q,v,a,datos)
        valor,*_=newton_euler(q,v,a,datos)
        residual=max(residual,np.max(np.abs(ref-valor)))
    assert residual<2e-10 and residuo_dh<2e-12
    instantes,q=zip(*construir_trayectoria(datos))
    q=np.array(q)
    qd=np.gradient(q,instantes,axis=0,edge_order=2)
    qdd=np.gradient(qd,instantes,axis=0,edge_order=2)
    registros=[]
    parmax=np.zeros(6)
    margen=1.
    for t,qq,v,a in zip(instantes,q,qd,qdd):
        tcp,_=herramienta_dh(qq,datos)
        par,f,m=newton_euler(qq,v,a,datos)
        m+=np.cross(cbase,[0,0,peso_base])
        apoyo_resultante=np.array([-m[1],m[0]])/(f[2]+peso_base)
        d=float(min(apoyo-np.abs(apoyo_resultante)))
        margen=min(margen,d)
        parmax=np.maximum(parmax,np.abs(par))
        registros.append([t,*qq,*v,*par,*tcp,d])
    condiciones=CONFIG["dimensionamiento"]
    alfa=condiciones["aceleracion_m_s2"]
    coef=condiciones["coef_rodadura"]*1.35
    velocidad=condiciones["velocidad_m_s"]
    laterales=condiciones.get("coeficientes_laterales",(.25,.45,.65))
    c_oruga=datos["ejes_oruga"]
    rpm=velocidad/c_oruga["radio_m"]*60/(2*np.pi)
    recta=mtot*(alfa+9.80665*coef)*c_oruga["radio_m"]/2
    giro={str(mu):c_oruga["radio_m"]*(mu*mtot*9.80665*c_oruga["entre_centros_m"]/
           (4*c_oruga["via_m"])+mtot*9.80665*coef/2) for mu in laterales}
    par_muestras=np.array(registros)[:,13:19]
    integral=getattr(np,"trapezoid",None)
    if integral is None:
        integral=np.trapz
    rms=np.sqrt(integral(par_muestras**2,instantes,axis=0)/(instantes[-1]-instantes[0]))
    factor_servicio=CONFIG["dimensionamiento"].get("factor_servicio_par",1.35)
    r=dict(revision=datos["revision"],muestras_por_estacion=len(registros),masa_kg=mtot,
           rango_jacobiano=int(np.linalg.matrix_rank(J)),sigma_min=s[-1],
           error_recuperacion_juntas_rad=float(np.max(np.abs(ejemplo-restaurada))),
           residuo_dinamica_max=float(residual),residuo_dh_max=float(residuo_dh),
           pares_pico_Nm=parmax.tolist(),
           pares_rms_Nm=rms.tolist(),
           factor_servicio_par=factor_servicio,
           pares_diseno_Nm=(factor_servicio*parmax).tolist(),
           velocidades_pico_rpm=(np.max(np.abs(qd),axis=0)*30/np.pi).tolist(),
           pares_catalogo_Nm=CONFIG["dimensionamiento"]["pares_catalogo_Nm"],
           margen_min_apoyo_mm=1000*margen,incertidumbre_apoyo_mm=margen_mm,
           traccion=dict(rpm_a_0_4_m_s=.4/c_oruga["radio_m"]*60/(2*np.pi),
                         velocidad_m_s=velocidad,rpm_pico=rpm,coef_lateral_max=max(laterales),
                         aceleracion_recta_m_s2=alfa,coef_rodadura_adverso=coef,
                         par_por_oruga_Nm=recta,par_giro_por_oruga_Nm=giro))
    columnas=["t_s",*[f"q{i}_rad" for i in range(1,7)],*[f"qd{i}_rad_s" for i in range(1,7)],
              *[f"tau{i}_Nm" for i in range(1,7)],"tcp_x_m","tcp_y_m","tcp_z_m","margen_apoyo_m"]
    if serie == "R07":
        columnas.extend(f"qdd{i}_rad_s2" for i in range(1,7))
        registros = [[*registro,*a] for registro,a in zip(registros,qdd)]
    if serie in ("R03","R04","R05","R06","R07"):
        r["orientacion_banco"]=ciclo_orientacion(datos,salida,serie)
    (salida/f"tabla_dh_{serie.lower()}.json").write_text(json.dumps(tabla_dh(datos),indent=2)+"\n")
    with (salida/f"trayectoria_{serie.lower()}.csv").open("w",encoding="utf-8",newline="") as f:
        csv.writer(f).writerows([columnas,*registros])
    (salida/f"simulacion_{serie.lower()}.json").write_text(json.dumps(r,ensure_ascii=False,indent=2)+"\n")
    print(json.dumps(r,ensure_ascii=False,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--salida",type=Path,default=ROOT/"build/redisenio")
    p.add_argument("--serie",default="R02",choices=["R02","R03","R04","R05","R06","R07"])
    a=p.parse_args()
    verificar(a.salida.resolve(),a.serie)
