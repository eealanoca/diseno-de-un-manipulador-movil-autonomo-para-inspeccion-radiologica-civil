"""Velocidad de tránsito R05 calculada por frenado, percepción y par."""

import argparse
import csv
import json
from math import cos, hypot, pi, sin, sqrt
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from cad.orugas6r.geometria import CONFIG


def comprobar(salida,serie="r05"):
    def leer(nombre):
        return json.loads((salida/nombre).read_text(encoding="utf-8"))
    ajustes=CONFIG["percepcion_r05"]
    sensores=leer(f"sensores_{serie}.json")
    transporte=leer(f"transporte_{serie}.json")
    seleccion=leer(f"seleccion_{serie}.json")["resultados"]
    geometria=leer(f"verificacion_{serie}.json")
    requiere=CONFIG["dimensionamiento"]["velocidad_m_s"]
    distancia=ajustes["distancia_frontal_util_m"]
    distancia_fija=(ajustes["margen_libre_m"]+ajustes["incertidumbre_distancia_m"]
                   +ajustes.get("reserva_frente_m",.050))
    respuesta=ajustes["latencia_total_s"]
    freno=transporte["aceleracion_frenado_m_s2"]
    limite_percepcion=freno*(sqrt(respuesta**2+2*(distancia-distancia_fija)/freno)-respuesta)
    motriz=leer(f"propiedades_{serie}.json")["ejes_oruga"]["radio_m"]
    limite_rpm=seleccion["OG_I"]["rpm_cotejo"]*pi*motriz/30
    reaccion=requiere*respuesta
    frenar=requiere**2/(2*freno)
    despeje_m=distancia_fija+reaccion+frenar
    recinto=json.loads((ROOT/"escenarios/recinto.json").read_text(encoding="utf-8"))
    acercamiento=(700-CONFIG["alcance_mesa_mm"])/1000
    estaciones={}
    for nombre in ("recogida","entrega"):
        est=recinto["estaciones"][nombre]
        x,y,psi=est["pose_xy_yaw"]
        xf,yf=x+acercamiento*cos(psi),y+acercamiento*sin(psi)
        x0,y0,x1,y1=recinto["cajas"][est["equipo"]]["xmin_ymin_xmax_ymax_m"]
        despeje=hypot(max(x0-xf,0.,xf-x1),max(y0-yf,0.,yf-y1))
        frente=geometria.get("estiba_extremos_x_mm",[0,geometria["estiba_radio_conservador_mm"]])[1]
        estaciones[nombre]={"nodo_ruta":[x,y,psi],"pose_mesa":[xf,yf,psi],
                            "despeje_casco_a_mesa_m":despeje-frente/1000}
    sin_energia={}
    mu=transporte["coef_rodadura"]
    # En un corte total el puente de potencia deja de mandar par de frenado.
    # Esto cuantifica la limitación del chasis, independiente del brazo frenado.
    for deg in (0,3,5):
        rad=deg*pi/180
        desac=9.80665*(mu*cos(rad)-sin(rad))
        sin_energia[str(deg)]={"desaceleracion_m_s2":desac,
            "distancia_m":requiere*requiere/(2*desac) if desac>0 else None}
    pasa={
        "distancia":despeje_m<=distancia,
        "linea_de_vision":all(not sensores[k]["oclusiones"] for k in ("LiDAR","camara")),
        "par_y_velocidad_nominales":all(seleccion[k]["pasa_cotejo"] for k in ("OG_I","OG_D")),
        "despeje_aproximacion":all(e["despeje_casco_a_mesa_m"]>=recinto["margen_m"] for e in estaciones.values()),
    }
    r=dict(revision=geometria["revision"],velocidad_frontal_propuesta_m_s=requiere,
           techo_por_frenado_y_percepcion_m_s=limite_percepcion,techo_nominal_por_rpm_m_s=limite_rpm,
           respuesta_s=respuesta,frenado_m_s2=freno,reserva_frontal_m=distancia_fija,
           distancia_reaccion_m=reaccion,distancia_frenado_m=frenar,
           distancia_requerida_m=despeje_m,distancia_util_asumida_m=distancia,
           avance_estacion_m=acercamiento,poses_estacion=estaciones,
           corte_total_traccion_sin_freno=sin_energia,
           restricciones=["Recta y hacia delante. Giro en el sitio con parada programada.",
                           "Frenos del brazo y pasador de pinza aplicados y confirmados.",
                           "El LiDAR y la cámara apoyan la navegación; no realizan la función de seguridad."],
           pasa=pasa)
    (salida/f"navegacion_{serie}.json").write_text(json.dumps(r,ensure_ascii=False,indent=2)+"\n")
    with (salida/f"frenado_navegacion_{serie}.csv").open("w",encoding="utf-8",newline="") as f:
        w=csv.writer(f)
        w.writerow(["t_s","v_m_s","recorrido_m"])
        for t in sorted(set([i*.01 for i in range(1+int(100*(respuesta+requiere/freno)))]
                            +[respuesta,respuesta+requiere/freno])):
            u=max(0.,min(t-respuesta,requiere/freno))
            w.writerow([t,max(0.,requiere-freno*u),
                         requiere*min(t,respuesta)+requiere*u-.5*freno*u*u])
    print(json.dumps(r,ensure_ascii=False))
    if not all(pasa.values()):
        raise ValueError("Velocidad o campo visual fuera de los supuestos de diseño.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--serie",choices=("R05","R06","R07"),default="R05")
    a=p.parse_args()
    comprobar(a.salida.resolve(),a.serie.lower())
