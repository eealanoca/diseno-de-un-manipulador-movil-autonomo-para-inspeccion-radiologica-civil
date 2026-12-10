"""Ensayo de interrupción eléctrica con dinámica libre y frenos pasivos."""

import argparse
import csv
import json
from math import cos, hypot, radians, sin
from pathlib import Path
import sys

import numpy as np
from scipy.integrate import solve_ivp

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from cad.orugas6r.geometria import CONFIG
from cad.orugas6r.dimensionamiento_pinza_r04 import retencion
from cad.orugas6r.parametros_frenos_r05 import especificacion
from cad.orugas6r.simulacion import cadena, herramienta, masa_y_gravedad, newton_euler

CERO = np.zeros(6)
G = 9.80665
HORIZONTE = .55
PASO_SALIDA = .0025
VEL_FRICCION = .004


def medidas(q,qd,qdd,datos,g):
    tcp, rotacion = herramienta(q,datos)
    # Aceleración del centro de carga mediante la misma recursión que el par.
    posiciones, matrices, ejes = cadena(q,datos)
    w, alpha, a = np.zeros(3), np.zeros(3), np.zeros(3)
    for i,(eje,v,ac) in enumerate(zip(ejes,qd,qdd)):
        if i:
            d = posiciones[i]-posiciones[i-1]
            a += np.cross(alpha,d)+np.cross(w,np.cross(w,d))
        alpha += ac*eje+np.cross(w,v*eje)
        w += v*eje
    carga = datos["cuerpos"]["Carga"]
    r = matrices[-1] @ (np.array(carga["com"])+[datos["tcp_m"],0,0])
    fuerza = carga["masa"]*(a+np.cross(alpha,r)+np.cross(w,np.cross(w,r))+g)
    semilados=np.array([.030,.060,.040])
    z_min = tcp[2]-np.abs(rotacion[2,:])@semilados
    return tcp, float(np.linalg.norm(fuerza)), float(z_min)


def retardos(config,adverso):
    clave = "adverso" if adverso else "nominal"
    return np.array([config["retardo_s"][clave],config["rampa_s"][clave]], dtype=float)


def estado_estatico(q,datos,gravedad):
    return newton_euler(q,CERO,CERO,datos,gravedad=gravedad)[0]


def aplicar_freno(t,velocidad,capacidad,activacion,rampa):
    fraccion = np.clip((t-activacion)/rampa,0.,1.)
    return -capacidad*fraccion*np.tanh(velocidad/VEL_FRICCION)


def simular(caso, datos, capacidad, activacion, rampa, estabilizadores):
    q0 = np.array(caso["q_rad"])
    v0 = np.array(caso["qd_rad_s"])
    g = np.array(caso["gravedad_equivalente_m_s2"])
    bloqueado = caso["preaplicado"]

    def derivar(t,z):
        q,v = z[:6],z[6:]
        masa,_ = masa_y_gravedad(q,datos)
        carga = newton_euler(q,v,CERO,datos,gravedad=g)[0]
        par = aplicar_freno(t,v,capacidad,activacion,rampa)
        return np.r_[v,np.linalg.solve(masa,par-carga)]

    tiempos = np.linspace(0.,HORIZONTE,1+round(HORIZONTE/PASO_SALIDA))
    if bloqueado:
        estados = np.repeat(np.r_[q0,CERO][None,:],len(tiempos),axis=0)
    else:
        solucion = solve_ivp(derivar,(0.,HORIZONTE),np.r_[q0,v0],method="Radau",
                             t_eval=tiempos,max_step=.006,atol=2e-8,rtol=8e-7)
        if not solucion.success:
            raise RuntimeError(solucion.message)
        estados = solucion.y.T
    fuerzas,posiciones,cotas,pares,apoyos,sin_estabilizar,reaccion_frontal = [],[],[],[],[],[],[]
    en_mesa=estabilizadores and caso["id"]!="estiba_en_pendiente_freno_preaplicado"
    base=datos.get("base_apoyos_desplegados",datos["cuerpos"]["Base"]) if en_mesa else datos["cuerpos"]["Base"]
    semiejes=np.array(CONFIG["maniobra_r04"]["semi_apoyo_m"])
    for t,(q,v) in zip(tiempos,zip(estados[:,:6],estados[:,6:])):
        ac = CERO if bloqueado else derivar(t,np.r_[q,v])[6:]
        tcp,fuerza,z_min = medidas(q,v,ac,datos,g)
        posiciones.append(tcp)
        fuerzas.append(fuerza)
        cotas.append(z_min)
        pares.append(estado_estatico(q,datos,g) if bloqueado else aplicar_freno(t,v,capacidad,activacion,rampa))
        _,reaccion,momento=newton_euler(q,v,ac,datos,gravedad=g)
        base_f=base["masa"]*g
        momento+=np.cross(base["com"],base_f)
        fuerza_vertical=(reaccion+base_f)[2]
        presion=np.array([-momento[1],momento[0]])/fuerza_vertical
        apoyo=min(semiejes-np.abs(presion))
        sin_estabilizar.append(float(apoyo))
        if en_mesa:
            apoyo=min(presion[0]+estabilizadores["apoyo_x_trasero_m"],
                      estabilizadores["apoyo_x_delantero_conservador_m"]-presion[0],
                      estabilizadores["apoyo_y_conservador_m"]-abs(presion[1]))
            intervalo=estabilizadores["apoyo_x_delantero_conservador_m"]+estabilizadores["apoyo_x_trasero_m"]
            reaccion_frontal.append(max(0.,float(
                fuerza_vertical*(presion[0]+estabilizadores["apoyo_x_trasero_m"])/intervalo)))
        apoyos.append(float(apoyo))
    posiciones, pares = np.array(posiciones),np.array(pares)
    fuerza_estatica=np.abs(estado_estatico(estados[-1,:6],datos,g))
    margen_capacidad=np.divide(capacidad,np.maximum(fuerza_estatica,1e-8))
    movimiento=np.max(np.abs(estados[:,6:]),axis=1)
    pendientes=np.flatnonzero(movimiento>.012)
    t_asentamiento = float(tiempos[pendientes[-1]+1]) if pendientes.size and pendientes[-1]+1<len(tiempos) else (
        0. if not pendientes.size else None)
    energia=np.trapezoid(np.abs(pares*estados[:,6:]),tiempos,axis=0)
    salida = dict(caso=caso["id"],retardo_s=activacion.tolist(),rampa_s=rampa.tolist(),
                  velocidad_final_rad_s=movimiento[-1],tiempo_asentamiento_s=t_asentamiento,
                  giro_max_deg=np.rad2deg(np.max(np.abs(estados[:,:6]-q0),axis=0)).tolist(),
                  par_estatico_Nm=fuerza_estatica.tolist(),factor_retencion_min=float(min(margen_capacidad)),
                  desplazamiento_tcp_mm=1000*float(np.max(np.linalg.norm(posiciones-posiciones[0],axis=1))),
                  descenso_tcp_mm=1000*float(posiciones[0,2]-np.min(posiciones[:,2])),
                  cota_inferior_min_mm=1000*min(cotas),cota_inferior_inicial_mm=1000*cotas[0],
                  fuerza_pico_carga_N=max(fuerzas),energia_juntas_J=energia.tolist(),
                  margen_min_apoyo_mm=1000*min(apoyos),
                  margen_solo_orugas_mm=1000*min(sin_estabilizar),
                  fuerza_delantera_max_N=max(reaccion_frontal,default=0.))
    csv=np.column_stack([tiempos,estados,posiciones,pares,fuerzas,cotas])
    return salida,csv


def trayectorias(salida,serie):
    def leer(nombre):
        with (salida/nombre).open(newline="",encoding="utf-8") as f:
            registros=list(csv.DictReader(f))
        q=np.array([[float(r[f"q{i}_rad"]) for i in range(1,7)] for r in registros])
        qd=np.array([[float(r[f"qd{i}_rad_s"]) for i in range(1,7)] for r in registros])
        return q,qd
    return leer(f"trayectoria_{serie}.csv"),leer(f"orientacion_{serie}.csv")


def candidatos(salida,datos,estiba,serie):
    (q,qd),(espacial,vel_espacial) = trayectorias(salida,serie)
    vertical=np.array([0.,0.,G])
    q_estiba = np.deg2rad(estiba)
    q_mesa = q[-1]
    vector_pc=np.array([herramienta(z,datos)[0] for z in q])
    velocidades=np.linalg.norm(qd,axis=1)
    energia=np.array([.5*v@masa_y_gravedad(a,datos)[0]@v for a,v in zip(q,qd)])
    cerca = np.flatnonzero((vector_pc[:,0]>.55) & (vector_pc[:,2]>.810) &
                           (vector_pc[:,2]<.86) & (velocidades>.01))
    i_descenso=(cerca[np.argmax(velocidades[cerca])] if cerca.size else int(np.argmax(velocidades)))
    i_energia=int(np.argmax(energia))
    i_espacial=int(np.argmax(np.linalg.norm(vel_espacial,axis=1)))
    cerca_mesa = np.flatnonzero((vector_pc[:,0]>.55) & (vector_pc[:,2]>.787) &
                               (vector_pc[:,2]<.803) & (velocidades>.005))
    i_mesa = cerca_mesa[-1] if cerca_mesa.size else max(0,len(q)-6)

    def caso(id_,pos,vel,gravedad=vertical,*,preaplicado=False,adverso=False):
        return dict(id=id_,q_rad=pos.tolist(),qd_rad_s=vel.tolist(),
                    gravedad_equivalente_m_s2=gravedad.tolist(),
                    preaplicado=preaplicado,adverso=adverso)
    pendiente=radians(CONFIG["maniobra_r04"]["pendiente_max_deg"])
    g_transito=np.array([G*sin(pendiente)+.60,G*sin(pendiente),G*cos(pendiente)**2])
    return [
        caso("mesa_apoyada_freno_preaplicado",q_mesa,CERO,preaplicado=True),
        caso("estiba_en_pendiente_freno_preaplicado",q_estiba,CERO,g_transito,preaplicado=True),
        caso("corte_extendido_alto",q[i_descenso],CERO),
        caso("corte_durante_descenso",q[i_descenso],qd[i_descenso]),
        caso("corte_durante_elevacion",q[i_descenso],-qd[i_descenso]),
        caso("corte_maxima_energia",q[i_energia],qd[i_energia]),
        caso("corte_orientacion",espacial[i_espacial],vel_espacial[i_espacial]),
        caso("sensibilidad_cierre_lento",q[i_descenso],qd[i_descenso],adverso=True),
        caso("corte_cerca_del_apoyo",q[i_mesa],qd[i_mesa]),
    ]


def verificar(salida,serie="r05",solo_entradas=False):
    datos=json.loads((salida/f"propiedades_{serie}.json").read_text(encoding="utf-8"))
    if datos["revision"]!=CONFIG["revision"]:
        raise ValueError("La revisión del CAD difiere de la configuración de corte.")
    conf=CONFIG["frenos_r05"]
    capacidad=np.array(conf["capacidad_min_Nm"])
    if capacidad.shape != (6,) or np.any(capacidad<0):
        raise ValueError("Especificar seis pares pasivos de freno.")
    ensayos=candidatos(salida,datos,CONFIG["estiba_deg"],serie)
    entrada=dict(revision=datos["revision"],frenos=conf,configuracion=ensayos,
                 horizonte_s=HORIZONTE,paso_s=PASO_SALIDA,regularizacion_rad_s=VEL_FRICCION)
    (salida/f"entradas_corte_{serie}.json").write_text(json.dumps(entrada,indent=2)+"\n")
    if solo_entradas:
        return
    resumen=[]
    seguro=json.loads((salida/f"seguro_pinza_{serie}.json").read_text(encoding="utf-8"))
    ruta_estabilizadores=salida/f"estabilizadores_{serie}.json"
    estabilizadores=json.loads(ruta_estabilizadores.read_text()) if ruta_estabilizadores.is_file() else None
    frenos_principales=especificacion()
    for junta,freno in frenos_principales.items():
        if abs(capacidad[int(junta[-1])-1]-freno["par_min_Nm"])>1e-6:
            raise ValueError(f"El freno configurado de {junta} difiere del que se modeló.")
    columnas=["t_s",*[f"q{i}_rad" for i in range(1,7)],*[f"qd{i}_rad_s" for i in range(1,7)],
              "tcp_x_m","tcp_y_m","tcp_z_m",*[f"tau{i}_Nm" for i in range(1,7)],"fuerza_carga_N","cota_inferior_m"]
    for caso in ensayos:
        apertura,rampa=retardos(conf,caso["adverso"])
        resultado,traza=simular(caso,datos,capacidad,apertura,rampa,estabilizadores)
        # Todo el pico del portacarga se puede concentrar en una sola llave.
        fuerza=resultado["fuerza_pico_carga_N"]
        brida=datos["cuerpos"]["Brida"]
        masa_carga=datos["cuerpos"]["Carga"]["masa"]
        resistencia=retencion(masa_carga,max(0.,fuerza/masa_carga-G),brida["masa"],
                              1000*hypot(*brida["com"]),tornilleria_MPa=640.)
        par_axial=seguro["par_retroceso_sin_friccion_Nm"]*fuerza/150
        resultado["par_apertura_sin_friccion_Nm"]=par_axial
        resultado["factor_pestillo"]=seguro["par_comprobacion_Nm"]/max(par_axial,1e-6)
        resultado["juego_apertura_mm"]=seguro["apertura_por_juego_enclavado_mm"]
        resultado["factor_min_fluencia_herramienta"]=resistencia["factor_fluencia_minimo"]
        resultado["engrane_minimo_mm"]=resistencia["engrane_minimo_mm"]
        resultado["tornilleria_comprobada"]="M2,5 de brida y M3 de dedos, clase 8.8, 640 MPa."
        resultado["pasa_retencion_movimiento_libre"]=(
            resultado["factor_retencion_min"]>=conf["factor_estatico_min"]
            and resultado["tiempo_asentamiento_s"] is not None
            and resultado["factor_pestillo"]>=3.0 and resultado["margen_min_apoyo_mm"]>0.
            and resistencia["pasa"]
            and (not estabilizadores or resultado["fuerza_delantera_max_N"]<=
                 estabilizadores["carga_compresion_por_apoyo_N"])
        )
        if caso["id"] not in ("estiba_en_pendiente_freno_preaplicado","corte_orientacion"):
            resultado["separacion_inicial_al_plano_mesa_mm"]=resultado["cota_inferior_inicial_mm"]-750
            resultado["separacion_min_al_plano_mesa_mm"]=resultado["cota_inferior_min_mm"]-750
        np.savetxt(salida/f"corte_{caso['id']}_{serie}.csv",traza,header=",".join(columnas),
                   comments="",delimiter=",")
        resumen.append(resultado)
        print(caso["id"],"descenso",round(resultado["descenso_tcp_mm"],2),
              "reserva",round(resultado["factor_retencion_min"],3),
              "fuerza",round(resultado["fuerza_pico_carga_N"],2),flush=True)
    energia_pico=np.max([c["energia_juntas_J"] for c in resumen],axis=0).tolist()
    (salida/f"corte_{serie}.json").write_text(json.dumps(dict(revision=datos["revision"],modelo_incluye_contacto=False,casos=resumen,
        energia_pico_por_junta_J=energia_pico),indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--serie",choices=("R05","R06","R07"),default="R05")
    p.add_argument("--solo-entradas",action="store_true")
    a=p.parse_args()
    verificar(a.salida.resolve(),a.serie.lower(),a.solo_entradas)
