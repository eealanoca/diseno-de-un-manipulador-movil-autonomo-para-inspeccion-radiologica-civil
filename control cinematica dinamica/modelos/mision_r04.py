"""Comprobación de carga útil, apoyo, tracción y ruta con el brazo recogido."""

import argparse
import csv
from itertools import product
import json
from math import atan2, cos, degrees, hypot, pi, radians, sin, sqrt
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.orugas6r.geometria import CONFIG
from cad.orugas6r.simulacion import cuerpos_dinamicos, newton_euler
from scripts.verificar_escenarios import cajas_del_caso, distancias_desde

GRAVEDAD = 9.80665


def leer(carpeta, nombre):
    return json.loads((carpeta/nombre).read_text(encoding="utf-8"))


def escribir_json(carpeta, nombre, datos):
    (carpeta/nombre).write_text(json.dumps(datos, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")


def escribir_csv(carpeta, nombre, filas):
    with (carpeta/nombre).open("w", newline="", encoding="utf-8") as archivo:
        tabla = csv.DictWriter(archivo, fieldnames=list(filas[0]))
        tabla.writeheader()
        tabla.writerows(filas)


def masa_carga(propiedades, masa):
    cuerpo = propiedades["cuerpos"]["Carga"]
    return {**propiedades, "cuerpos": {**propiedades["cuerpos"], "Carga": {
        **cuerpo, "masa": masa, "inercia": (np.array(cuerpo["inercia"])*masa/cuerpo["masa"]).tolist(),
    }}}


def propiedades_estiba(datos):
    q = np.deg2rad(CONFIG["estiba_deg"])
    base = datos["cuerpos"]["Base"]
    masas = [base["masa"]]
    centros = [np.array(base["com"])]
    inercias_z = [base["inercia"][2][2]]
    for i, cuerpo, local, posiciones, rotaciones, _ in cuerpos_dinamicos(q, datos):
        r = rotaciones[i]
        centro = posiciones[i] + r@local
        masas.append(cuerpo["masa"])
        centros.append(centro)
        inercias_z.append((r@cuerpo["inercia"]@r.T)[2, 2])
    masa = sum(masas)
    centro = np.average(centros, axis=0, weights=masas)
    i_z_origen = sum(i + m*(c[0]**2+c[1]**2) for i,m,c in zip(inercias_z, masas, centros))
    return masa, centro, i_z_origen


def reacciones(q, qd, qdd, datos, apoyo, fuerzas):
    par, fuerza, momento = newton_euler(q, qd, qdd, datos, reacciones=fuerzas)
    base = datos["cuerpos"]["Base"]
    peso = base["masa"]*GRAVEDAD
    momento += np.cross(base["com"], [0., 0., peso])
    centro_presion = np.array([-momento[1], momento[0]])/(fuerza[2]+peso)
    return par, float(min(apoyo-np.abs(centro_presion)))


def sobrecargas(salida, datos, apoyo, serie="r04"):
    with (salida/f"trayectoria_{serie}.csv").open(newline="", encoding="utf-8") as archivo:
        filas = list(csv.DictReader(archivo))
    tiempo = [float(f["t_s"]) for f in filas]
    q = np.array([[float(f[f"q{i}_rad"]) for i in range(1,7)] for f in filas])
    qd = np.array([[float(f[f"qd{i}_rad_s"]) for i in range(1,7)] for f in filas])
    qdd = np.gradient(qd, tiempo, axis=0, edge_order=2)
    nulos = np.zeros_like(qd)
    nominal = datos["cuerpos"]["Carga"]["masa"]
    resultado = {}
    fuerzas = np.empty((6,3))
    for caso, coef, vel, ace in (
        ("estatica", CONFIG["carga_r04"]["coef_prueba_estatica"], nulos, nulos),
        ("dinamica", CONFIG["carga_r04"]["coef_prueba_dinamica"], qd, qdd),
    ):
        masa = nominal*coef
        propiedades = masa_carga(datos, masa)
        picos = np.zeros(6)
        fuerzas_pico = np.zeros(6)
        margen_minimo = float("inf")
        if caso == "dinamica":
            escribir_json(salida,f"propiedades_prueba_{serie}.json",propiedades)
        for fila,qq,v,a in zip(filas,q,vel,ace):
            par, margen = reacciones(qq, v, a, propiedades, apoyo, fuerzas)
            picos = np.maximum(picos, np.abs(par))
            fuerzas_pico = np.maximum(fuerzas_pico,np.linalg.norm(fuerzas,axis=1))
            margen_minimo = min(margen_minimo, margen)
            if caso == "dinamica":
                for i, valor in enumerate(par,1):
                    fila[f"tau{i}_Nm"] = valor
                fila["margen_apoyo_m"] = margen
        resultado[caso] = {"coeficiente":coef, "masa_kg":masa, "pares_pico_Nm":picos.tolist(),
                           "fuerzas_resultantes_juntas_N":fuerzas_pico.tolist(),
                           "margen_minimo_mm":1000*margen_minimo, "muestras":len(filas)}
    escribir_csv(salida,f"trayectoria_prueba_{serie}.csv",filas)
    return resultado


def transporte(salida, datos, configuracion, apoyo, serie="r04"):
    masa, centro, inercia_z = propiedades_estiba(datos)
    tierra = datos["ejes_oruga"]
    radio, via = tierra["radio_m"], tierra["via_m"]
    eta = configuracion["rendimiento_transmision"]
    friccion_rodar = CONFIG["dimensionamiento"]["coef_rodadura"]*1.35
    friccion_girar = max(CONFIG["dimensionamiento"].get("coeficientes_laterales",(.25,.45,.65)))
    pendiente = radians(configuracion["pendiente_max_deg"])
    pendiente_giro = radians(configuracion.get("pendiente_giro_max_deg",3.))
    if not 0 <= pendiente_giro <= pendiente:
        raise ValueError("La pendiente para girar debe estar dentro de la de traslado.")
    freno = configuracion["frenado_m_s2"]
    velocidad = CONFIG["dimensionamiento"]["velocidad_m_s"]
    omega = configuracion["velocidad_giro_rad_s"]
    alfa = configuracion["aceleracion_giro_rad_s2"]
    casos = []
    for fase, ax, ay, az, rodar, girar in (
            ("parada",0.,0.,0.,0.,0.),
            ("acelerar",CONFIG["dimensionamiento"]["aceleracion_m_s2"],0.,0.,1.,0.),
            ("frenar",-freno,0.,0.,1.,0.),
            ("marcha_atras",-CONFIG["dimensionamiento"]["aceleracion_m_s2"],0.,0.,-1.,0.),
            ("frenar_atras",freno,0.,0.,-1.,0.),
            ("giro_izquierda",0.,configuracion["aceleracion_lateral_m_s2"],alfa,0.,1.),
            ("giro_derecha",0.,-configuracion["aceleracion_lateral_m_s2"],-alfa,0.,-1.),
            ("frenar_giro_izquierda",0.,configuracion["aceleracion_lateral_m_s2"],-alfa,0.,1.),
            ("frenar_giro_derecha",0.,-configuracion["aceleracion_lateral_m_s2"],alfa,0.,-1.),
    ):
        limite = pendiente_giro if girar else pendiente
        condiciones = list(product((-limite,0.,limite),repeat=2))
        if girar and limite < pendiente:
            condiciones.extend(product((-pendiente,pendiente),repeat=2))
        for cabeceo, balanceo in condiciones:
            gx = GRAVEDAD*sin(cabeceo)
            gy = GRAVEDAD*sin(balanceo)*cos(cabeceo)
            gz = GRAVEDAD*cos(cabeceo)*cos(balanceo)
            zx, zy = centro[:2]-centro[2]*np.array([ax+gx,ay+gy])/gz
            normal = masa*gz
            f_x = masa*(ax+gx)+rodar*friccion_rodar*normal
            f_y = masa*(ay+gy)
            m_z = (inercia_z*az + girar*(friccion_girar*normal*tierra["entre_centros_m"]/4
                    + friccion_rodar*normal*via/2) + masa*(centro[0]*(ay+gy)-centro[1]*(ax+gx)))
            izq, derecha = f_x/2-m_z/via, f_x/2+m_z/via
            n_izq, n_derecha = normal*(.5+zy/via), normal*(.5-zy/via)
            mu = max(hypot(izq/n_izq, f_y/normal), hypot(derecha/n_derecha, f_y/normal))
            margen = float(min(apoyo[0]-abs(zx), apoyo[1]-abs(zy)))
            casos.append(dict(caso=fase,cabeceo_rad=cabeceo,balanceo_rad=balanceo,ax_m_s2=ax,
                ay_m_s2=ay,alfa_rad_s2=az,sentido_recta=rodar,sentido_giro=girar,
                apoyo_x_m=zx,apoyo_y_m=zy,par_I_Nm=izq*radio/eta,par_D_Nm=derecha*radio/eta,
                adherencia_requerida=mu,margen_mm=1000*margen,
                permitido=int(max(abs(cabeceo),abs(balanceo))<=limite)))
    escribir_csv(salida,f"casos_transporte_{serie}.csv",casos)
    previstos = [f for f in casos if f["permitido"]]
    descartados = [f for f in casos if not f["permitido"]]
    return dict(masa_estiba_kg=masa,com_estiba_m=centro.tolist(),inercia_z_kg_m2=float(inercia_z),
        semi_apoyo_m=apoyo.tolist(), pendiente_max_deg=degrees(pendiente),
        pendiente_giro_max_deg=degrees(pendiente_giro), rendimiento=eta,
        aceleracion_frenado_m_s2=freno,muestras=len(casos),
        muestras_permitidas=len(previstos),
        coef_rodadura=friccion_rodar,coef_lateral_giro=friccion_girar,
        velocidad_recta_m_s=velocidad,velocidad_giro_rad_s=omega,
        rpm_pico=max(velocidad,via*omega/2)*30/(np.pi*radio),
        margen_minimo_mm=min(f["margen_mm"] for f in previstos),
        par_pico_por_oruga_Nm=max(abs(f[k]) for k in ("par_I_Nm","par_D_Nm") for f in previstos),
        adherencia_requerida=max(f["adherencia_requerida"] for f in previstos),
        adherencia_pico_casos_descartados=max((f["adherencia_requerida"] for f in descartados),default=None),
        adherencia_referencia=configuracion["adherencia_longitudinal_minima"])


def mando_ruta(waypoints, salida_yaw, llegada_yaw, tierra, configuracion, *, velocidad_max=None):
    """Perfil nominal para el suelo del recinto, con parada antes de cada giro."""
    inicio = np.array(waypoints[0])
    yaw = salida_yaw
    tiempo = 0.
    muestras = []
    v_max = velocidad_max or CONFIG["dimensionamiento"]["velocidad_m_s"]
    a_max = min(CONFIG["dimensionamiento"]["aceleracion_m_s2"],configuracion["frenado_m_s2"])
    w_max = configuracion["velocidad_giro_rad_s"]
    alfa_max = configuracion["aceleracion_giro_rad_s2"]

    def tramo(final, delta_yaw):
        nonlocal tiempo,inicio,yaw
        d = final-inicio
        longitud = hypot(*d)
        giro = abs(delta_yaw)>1e-12
        recorrido = abs(delta_yaw) if giro else longitud
        if recorrido<1e-12:
            return
        rapidez, aceleracion = (w_max,alfa_max) if giro else (v_max,a_max)
        duracion = max(1.875*recorrido/rapidez,sqrt(10*recorrido/(sqrt(3)*aceleracion)))
        for u in np.linspace(0.,1.,max(2,int(np.ceil(duracion/.05))+1))[bool(muestras):]:
            p = u**3*(10-15*u+6*u*u)
            pd = 30*u*u*(1-u)**2/duracion
            pdd = 60*u*(1-u)*(1-2*u)/duracion**2
            x,y = inicio+p*d
            v,w = longitud*pd,delta_yaw*pd
            lineal,angular = longitud*pdd,delta_yaw*pdd
            conversion = 30/(pi*tierra["radio_m"])
            lado = w*tierra["via_m"]/2
            muestras.append(dict(t_s=tiempo+u*duracion,modo="giro" if giro else "recta",
                x_m=x,y_m=y,yaw_rad=yaw+p*delta_yaw,
                v_m_s=v,w_rad_s=w,a_m_s2=lineal,alfa_rad_s2=angular,
                rpm_I=(v-lado)*conversion,rpm_D=(v+lado)*conversion))
        inicio,yaw,tiempo = final,yaw+delta_yaw,tiempo+duracion

    for final in map(np.array,waypoints[1:]):
        d = final-inicio
        diferencia = atan2(d[1],d[0])-yaw
        tramo(inicio,atan2(sin(diferencia),cos(diferencia)))
        tramo(final,0.)
    diferencia = llegada_yaw-yaw
    tramo(inicio,atan2(sin(diferencia),cos(diferencia)))
    return muestras


def rutas(salida, radio_mm, tierra, configuracion, serie="r04"):
    recinto = leer(ROOT/"escenarios","recinto.json")
    paso = recinto["paso_m"]
    # Se conserva el presupuesto del recinto. Una envolvente mayor obliga a
    # recalcular ambos corredores con las reservas del escenario.
    radio = max(recinto["radio_base_m"], float(radio_mm)/1000)
    if radio > CONFIG.get("radio_estiba_max_mm",300)/1000:
        raise ValueError("La envolvente en carga supera la cota de esta revisión.")
    holgura = radio + recinto["margen_m"]
    origen, destino = [
        tuple(round(v/paso) for v in recinto["estaciones"][e]["pose_xy_yaw"][:2])
        for e in ("recogida","entrega")]
    filas, temporal, longitudes = [], [], {}
    for variante in ("S01","S02"):
        cajas = [c["xmin_ymin_xmax_ymax_m"]
                 for c in cajas_del_caso(recinto, recinto["variantes"][variante]).values()]
        padres = {}
        distancias = distancias_desde(origen,recinto["limites_m"],paso,holgura,cajas,padres)
        if destino not in distancias:
            raise ValueError(f"Sin ruta con carga para {variante}.")
        camino = [destino]
        while camino[-1] != origen:
            camino.append(padres[camino[-1]])
        camino.reverse()
        longitudes[variante] = distancias[destino]*paso
        for i,(a,b) in enumerate(zip(camino,camino[1:])):
            filas.append(dict(escenario=variante,paso=i+1,x0_m=a[0]*paso,y0_m=a[1]*paso,
                              x1_m=b[0]*paso,y1_m=b[1]*paso,yaw_rad=atan2(b[1]-a[1],b[0]-a[0])))
        vertices = [camino[0]]
        for a,b,c in zip(camino,camino[1:],camino[2:]):
            if (b[0]-a[0],b[1]-a[1])!=(c[0]-b[0],c[1]-b[1]):
                vertices.append(b)
        vertices.append(camino[-1])
        muestras = mando_ruta([(x*paso,y*paso) for x,y in vertices],
            recinto["estaciones"]["recogida"]["pose_xy_yaw"][2],
            recinto["estaciones"]["entrega"]["pose_xy_yaw"][2],tierra,configuracion)
        temporal.extend(dict(escenario=variante,**muestra) for muestra in muestras)
    escribir_csv(salida,f"rutas_carga_{serie}.csv",filas)
    escribir_csv(salida,f"referencia_transito_{serie}.csv",temporal)
    return longitudes


def verificar(salida,serie="r04"):
    datos = leer(salida,f"propiedades_{serie}.json")
    calculo = leer(salida,f"simulacion_{serie}.json")
    geometria = leer(salida,f"verificacion_{serie}.json")
    configuracion = CONFIG["maniobra_r04"]
    carga = datos["cuerpos"]["Carga"]["masa"]
    if abs(carga-CONFIG["carga_r04"]["masa_kg"])>1e-9:
        raise ValueError("La masa de la carga física difiere de la especificación.")
    apoyo = np.array(configuracion["semi_apoyo_m"])
    comp = sobrecargas(salida,datos,apoyo,serie)
    movilidad = transporte(salida,datos,configuracion,apoyo,serie)
    escribir_json(salida,f"transporte_{serie}.json",movilidad)
    distancias = rutas(salida,geometria["estiba_radio_conservador_mm"],datos["ejes_oruga"],configuracion,serie)
    requerimiento = CONFIG["dimensionamiento"]["margen_sustentacion_mm"]
    limites_par = CONFIG["dimensionamiento"]["pares_catalogo_Nm"]
    pasa = {
        "estabilidad_manejo_nominal":calculo["margen_min_apoyo_mm"]>=requerimiento,
        "estabilidad_transporte_nominal":movilidad["margen_minimo_mm"]>=requerimiento,
        "adherencia_presupuesta":movilidad["adherencia_requerida"]<=movilidad["adherencia_referencia"],
        "sobrecarga_estatica":comp["estatica"]["margen_minimo_mm"]>0
          and all(a<=b for a,b in zip(comp["estatica"]["pares_pico_Nm"],limites_par)),
        "sobrecarga_dinamica":comp["dinamica"]["margen_minimo_mm"]>0
          and all(a<=b for a,b in zip(comp["dinamica"]["pares_pico_Nm"],limites_par)),
    }
    informe = dict(revision=datos["revision"],carga_kg=carga,comparacion_sobrecargas=comp,
        rutas_recogida_entrega_m=distancias,criterios=pasa)
    escribir_json(salida,f"mision_{serie}.json",informe)
    print(json.dumps(informe,ensure_ascii=False,indent=2))
    if not all(pasa.values()):
        raise ValueError("Criterios calculados fuera de rango: "+", ".join(k for k in pasa if not pasa[k]))


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida",type=Path)
    parser.add_argument("--serie",choices=("R04","R05","R06","R07"),default="R04")
    args=parser.parse_args()
    verificar(args.salida.resolve(),args.serie.lower())
