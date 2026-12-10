"""Cierre paramétrico, retención en trayectoria y par de accionamiento del efector."""

import argparse
import csv
import json
from math import hypot, pi
from pathlib import Path

from geometria import PINZA_R03

GRAVEDAD_M_S2 = 9.80665
FUERZA_MORDAZA_N = PINZA_R03["fuerza_mordaza_N"]
RESISTENCIA_GUIA_N = PINZA_R03["resistencia_guia_N"]
PASO_HUSILLO_M = PINZA_R03["paso_husillo_mm"]/1000
RELACION_CORREA = PINZA_R03["dientes_husillo"]/PINZA_R03["dientes_motor"]
EFICIENCIA_CORREA = PINZA_R03["eficiencia_correa"]
INERCIA_REDUCIDA_KG_M2 = PINZA_R03["inercia_reducida_kg_m2"]
PAR_CATALOGO_NM = .10787315
CORRIENTE_CATALOGO_A = .43
CORRIENTE_VACIO_A = .08
VELOCIDAD_CATALOGO_RPM = 430.0
RADIO_PRIMITIVO_MOTRIZ_M = PINZA_R03["dientes_motor"]*PINZA_R03["paso_correa_mm"]/(2000*pi)
DURACION_CIERRE_S = 2.5
DURACION_PRECARGA_S = .25
CARRERA_MORDAZA_M = .005


def aceleracion_maxima(archivo):
    with archivo.open(newline="",encoding="utf-8") as f:
        datos=list(csv.DictReader(f))
    tiempos=[float(f["t_s"]) for f in datos]
    posiciones=[tuple(float(f[f"tcp_{e}_m"]) for e in "xyz") for f in datos]
    if len(tiempos)<3 or min(b-a for a,b in zip(tiempos,tiempos[1:]))<=0:
        raise ValueError("Se requieren tres muestras con instantes estrictamente crecientes")
    valores=[]
    for i in range(1,len(posiciones)-1):
        anterior=tiempos[i]-tiempos[i-1]
        posterior=tiempos[i+1]-tiempos[i]
        valores.append(hypot(*(2*((c-b)/posterior-(b-a)/anterior)/(anterior+posterior)
                               for a,b,c in zip(posiciones[i-1],posiciones[i],posiciones[i+1]))))
    return max(valores)


def demanda_cierre(eficiencia, archivo=None):
    """Obtiene muestras de consigna y demanda, no retroalimentación o contacto medido."""
    duracion=DURACION_CIERRE_S
    duracion_precarga=DURACION_PRECARGA_S
    cierre_por_mordaza=CARRERA_MORDAZA_M
    filas=[]
    for i in range(111):
        t=i*.025
        q=min(t/duracion,1.)
        cierre=q**3*(10-15*q+6*q*q)
        vel_m_s=cierre_por_mordaza*30*q*q*(1-q)**2/duracion
        acel_m_s2=cierre_por_mordaza*60*q*(1-q)*(1-2*q)/duracion**2
        normal=FUERZA_MORDAZA_N*min(max((t-duracion)/duracion_precarga,0.),1.)
        rpm=vel_m_s/PASO_HUSILLO_M*60*RELACION_CORREA
        par_husillo=2*(normal+RESISTENCIA_GUIA_N)*PASO_HUSILLO_M/(2*pi*eficiencia)
        par_motor=(par_husillo/(RELACION_CORREA*EFICIENCIA_CORREA)
                   +INERCIA_REDUCIDA_KG_M2*abs(acel_m_s2)*2*pi/ PASO_HUSILLO_M*RELACION_CORREA)
        corriente=CORRIENTE_VACIO_A+(CORRIENTE_CATALOGO_A-CORRIENTE_VACIO_A)*par_motor/PAR_CATALOGO_NM
        filas.append((t,130-1000*2*cierre_por_mordaza*cierre,normal,rpm,par_husillo,par_motor,corriente))
    if archivo is not None:
        with archivo.open("w",newline="",encoding="utf-8") as f:
            w=csv.writer(f)
            w.writerow(("tiempo_s","luz_mm","normal_por_mordaza_N","velocidad_gearmotor_rpm",
                        "par_husillo_Nm","par_gearmotor_Nm","corriente_estimada_A"))
            w.writerows(filas)
    return {
        "eficiencia_husillo_asumida":eficiencia,
        "max_par_husillo_Nm":max(f[4] for f in filas),
        "max_par_gearmotor_Nm":max(f[5] for f in filas),
        "diferencia_tension_correa_N":max(f[5] for f in filas)/RADIO_PRIMITIVO_MOTRIZ_M,
        "max_corriente_estimada_A":max(f[6] for f in filas),
        "max_rpm_gearmotor":max(f[3] for f in filas),
        "margen_frente_punto_catalogo":PAR_CATALOGO_NM/max(f[5] for f in filas)
    }


def dimensionar(trayectoria, salida):
    propiedades=json.loads((salida/"propiedades_r03.json").read_text(encoding="utf-8"))
    masa=propiedades["cuerpos"]["Carga"]["masa"]
    aceleracion=max(aceleracion_maxima(archivo) for archivo in
                    (trayectoria,salida/"orientacion_r03.csv"))
    carga=masa*(GRAVEDAD_M_S2+aceleracion)
    cierre=[demanda_cierre(eta, salida/"cierre_pinza.csv" if eta==.2 else None) for eta in (.2,.3,.42)]
    r={
        "aceleracion_TCP_max_m_s2":aceleracion,
        "masa_pieza_kg":masa,
        "carga_tangencial_conservadora_N":carga,
        "factor_retencion_objetivo":3,
        "fuerza_objetivo_por_mordaza_N":FUERZA_MORDAZA_N,
        "cierre_y_precarga":[DURACION_CIERRE_S,DURACION_PRECARGA_S],
        "parametros_cierre":{
            "paso_husillo_m":PASO_HUSILLO_M,
            "relacion_correa":RELACION_CORREA,
            "eficiencia_correa":EFICIENCIA_CORREA,
            "resistencia_guia_N":RESISTENCIA_GUIA_N,
            "inercia_reducida_kg_m2":INERCIA_REDUCIDA_KG_M2,
            "carrera_mordaza_m":CARRERA_MORDAZA_M,
        },
        "motor_fuente":"https://www.pololu.com/product/5703/specs",
        "motor_punto_cotejo":{"par_Nm":PAR_CATALOGO_NM,"velocidad_rpm":VELOCIDAD_CATALOGO_RPM,
                             "corriente_A":CORRIENTE_CATALOGO_A},
        "retencion_por_rozamiento": [
            {"mu_asumido":mu,"normal_min_por_mordaza_N":3*carga/(2*mu),
             "factor_retencion":2*mu*FUERZA_MORDAZA_N/carga}
            for mu in (.15,.25,.35)],
        "cierre":cierre,
        "limites":["Contacto de Coulomb sin coeficiente medido.",
                   "Corriente estimada mediante interpolación respecto al punto de máxima eficiencia.",
                   "Duración térmica y retención con alimentación interrumpida requieren ensayo.",
                   "La diferencia de tensiones excluye la pretensión, que debe comprobarse con el proveedor del motor y de la correa."]
    }
    (salida/"dimensionamiento_pinza.json").write_text(json.dumps(r,ensure_ascii=False,indent=2)+"\n",
                                                    encoding="utf-8")
    if cierre[0]["max_par_gearmotor_Nm"]>=PAR_CATALOGO_NM or min(x["factor_retencion"]
            for x in r["retencion_por_rozamiento"])<3:
        raise ValueError("Los supuestos de dimensionamiento de la pinza requieren rediseño")
    return r


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--trayectoria",type=Path,required=True)
    p.add_argument("--salida",type=Path,required=True)
    a=p.parse_args()
    a.salida.mkdir(parents=True,exist_ok=True)
    print(json.dumps(dimensionar(a.trayectoria,a.salida),ensure_ascii=False,indent=2))
