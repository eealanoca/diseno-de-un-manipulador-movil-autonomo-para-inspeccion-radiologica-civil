"""Balance de cierre, retención geométrica y pérdida de alimentación en R04."""

import argparse
import json
from math import atan, cos, degrees, hypot, pi, radians, sqrt, tan
from pathlib import Path
import sys

RAIZ = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(RAIZ))

from dimensionamiento_pinza import (
    CARRERA_MORDAZA_M, DURACION_CIERRE_S, DURACION_PRECARGA_S, EFICIENCIA_CORREA,
    FUERZA_MORDAZA_N, GRAVEDAD_M_S2, INERCIA_REDUCIDA_KG_M2, PAR_CATALOGO_NM,
    PASO_HUSILLO_M, RELACION_CORREA, RESISTENCIA_GUIA_N, VELOCIDAD_CATALOGO_RPM,
    aceleracion_maxima, demanda_cierre,
)
from cad.orugas6r.geometria import CONFIG
from cad.orugas6r.valores_pinza_r04 import (
    ANCHO_LLAVE_MM, CHAFLAN_LLAVE_MM, COEF_PRUEBA_DINAMICA, COEF_PRUEBA_ESTATICA,
    FACTOR_FLUENCIA, FACTOR_RETENCION,
    HOLGURA_ANCHO_MM, HOLGURA_LONGITUD_MM, LONGITUD_LLAVE_MM, LUZ_ABIERTA_MM,
    LUZ_CERRADA_MM, MASA_CARGA_KG, PROFUNDIDAD_CAJERA_MM, PROYECCION_LLAVE_MM,
)

FUENTES = {
    "motor": "https://www.pololu.com/product/5703/specs",
    "laminado_316l": "https://otke-cdn.outokumpu.com/-/media/files/products/supra/outokumpu-supra-range-datasheet.pdf",
    "aluminio_6061_t6": "https://www.hydro.com/gb/global/aluminium/products/extruded-profiles/aluminium-extrusions-in-use/components-for-bicycles-and-cargobikes/",
    "comparacion_sobrecargas": "https://eur-lex.europa.eu/legal-content/ES/TXT/PDF/?uri=CELEX%3A32023R1230#page=75",
    "retroceso_husillo": "https://www.thomsonlinear.com/en/support/20150128-uk/",
}


def retencion(masa, aceleracion, masa_herramienta, centro_herramienta_mm, *, tornilleria_MPa=205):
    """Aplica toda la reacción de carga a una llave y una guía por desalineación."""
    fuerza = masa*(GRAVEDAD_M_S2+aceleracion)
    diseno = FACTOR_RETENCION*fuerza
    sobresale = PROYECCION_LLAVE_MM
    largo, ancho = LONGITUD_LLAVE_MM, ANCHO_LLAVE_MM
    longitud_guia = 172.0
    dist_extremo = 26.0
    dist_opuesto = longitud_guia-dist_extremo
    diametro_guia = 6.0
    inercia_guia = pi*diametro_guia**4/64
    modulo_guia = inercia_guia/(diametro_guia/2)
    deformacion_guia = diseno*dist_extremo**2*dist_opuesto**2/(3*193000*inercia_guia*longitud_guia)
    holgura_axial_mm = .35  # Presupuesto de juego, tolerancias y desgaste del accionamiento.
    engrane = sobresale-CHAFLAN_LLAVE_MM-holgura_axial_mm-deformacion_guia
    if engrane <= 0:
        raise ValueError("El acoplamiento pierde la longitud portante de la llave")

    brazo_dedo = CONFIG["geometria_mm"]["eje6_a_tcp"]+largo/2-55
    brazo_brida = CONFIG["geometria_mm"]["eje6_a_tcp"]+largo/2
    fuerza_herramienta = masa_herramienta*(GRAVEDAD_M_S2+aceleracion)
    momento_brida = fuerza*brazo_brida+fuerza_herramienta*centro_herramienta_mm
    esfuerzo_brida = hypot(momento_brida/20,sqrt(3)*(fuerza+fuerza_herramienta))/(pi*1.95**2/4)
    raiz_llave = 2*sqrt((fuerza*sobresale/(largo*ancho**2/6))**2
                        +3*(fuerza/(largo*ancho))**2)
    tornillo_area = pi*2.1**2/4
    carga_fijacion = fuerza*(1+sobresale/27)
    rosca_area = .5*pi*1.9*1.4
    # Tensiones nominales con reacción completa en una chaveta, no reparto ideal.
    valores = {
        "raiz_llave_316l": (raiz_llave,170),
        "aplastamiento_cajera_316l": (fuerza/(min(largo,ancho)*engrane),170),
        "corte_respaldo_cajera_316l": (sqrt(3)*fuerza/((11-PROFUNDIDAD_CAJERA_MM)*ancho),170),
        "flexion_dedo_6061_t6": (2*fuerza*brazo_dedo/(18*7**2/6),240),
        "flexion_guia_acero": (fuerza*dist_extremo*dist_opuesto/(longitud_guia*modulo_guia),205),
        "tornillo_m25_pastilla": (sqrt(3)*carga_fijacion/tornillo_area,205),
        "arrancamiento_rosca_pastilla": (sqrt(3)*carga_fijacion/rosca_area,170),
        "tornillo_m3_dedo": (sqrt(3)*fuerza*(1+brazo_dedo/15)/(pi*2.38**2/4),tornilleria_MPa),
        "tornillo_m25_brida": (esfuerzo_brida,tornilleria_MPa),
        "tornillo_m3_tapa_316l": (fuerza/(pi*2.38**2/4),170),
        "punzonamiento_tapa_316l": (sqrt(3)*fuerza/(pi*5.26*.35),170),
    }
    piezas = {
        nombre:{
            "tension_equivalente_MPa":tension,
            "limite_elastico_adoptado_MPa":limite,
            "factor_fluencia":limite/tension,
        }
        for nombre,(tension,limite) in valores.items()
    }
    factor_minimo = min(p["factor_fluencia"] for p in piezas.values())
    return {
        "masa_kg":masa, "aceleracion_adversa_m_s2":aceleracion,
        "fuerza_servicio_una_llave_N":fuerza, "fuerza_diseno_una_llave_N":diseno,
        "deformacion_guia_a_fuerza_diseno_mm":deformacion_guia,
        "juego_y_tolerancia_presupuestados_mm":holgura_axial_mm,
        "engrane_minimo_mm":engrane, "factor_fluencia_minimo":factor_minimo,
        "comprobaciones":piezas, "pasa":factor_minimo>=FACTOR_FLUENCIA and engrane>=2.5,
    }


def autobloqueo(fuerza):
    """Criterio de descenso de rosca trapezoidal con el motor desconectado."""
    diametro_medio_m = .008-PASO_HUSILLO_M/2
    cos_flanco = cos(radians(15))
    helix = atan(PASO_HUSILLO_M/(pi*diametro_medio_m))
    mu_critico = tan(helix)*cos_flanco
    mu_minimo = .08

    def par_descenso(mu):
        friccion_equivalente = mu/cos_flanco
        return fuerza*diametro_medio_m/2*(friccion_equivalente-tan(helix))/(1+friccion_equivalente*tan(helix))

    barrido = [
        {"mu":mu, "par_descenso_Nm":par_descenso(mu), "autobloquea":mu>mu_critico}
        for mu in (.04,.06,mu_minimo,.12,.16,.20)
    ]
    return {
        "angulo_helice_deg":degrees(helix), "mu_critico":mu_critico,
        "mu_minimo_exigido":mu_minimo, "carga_axial_diseno_N":fuerza,
        "par_descenso_a_mu_minimo_Nm":par_descenso(mu_minimo),
        "barrido":barrido, "pasa_para_mu_minimo":mu_minimo>mu_critico,
        "condicion":"La retención sin alimentación requiere mu estático medido de al menos 0,08 en la pareja real, con lubricante, desgaste y temperatura representativos. El balance examina retroceso por empuje axial, no autoaflojamiento por vibración ni impactos rotacionales.",
    }


def evaluar(salida, trayectorias, acel_base):
    acel_herramienta = max(aceleracion_maxima(t) for t in trayectorias)
    acel_servicio = acel_herramienta+acel_base
    acel_choque = max(acel_servicio,1.5)
    serie=CONFIG.get("revision","AETHER-M07-R04")[-3:].lower()
    propiedades_cad = salida/f"propiedades_{serie}.json"
    if propiedades_cad.is_file():
        cuerpo = json.loads(propiedades_cad.read_text(encoding="utf-8"))["cuerpos"]["Brida"]
        masa_brida, centro_brida = cuerpo["masa"], 1000*hypot(*cuerpo["com"])
    else:
        masa_brida, centro_brida = .65, 50.0
    hipotesis = (
        ("servicio_dinamico", MASA_CARGA_KG, acel_servicio),
        ("choque_nominal", MASA_CARGA_KG, acel_choque),
        ("referencia_sobrecarga_estatica", COEF_PRUEBA_ESTATICA*MASA_CARGA_KG, 0.0),
        ("referencia_sobrecarga_dinamica", COEF_PRUEBA_DINAMICA*MASA_CARGA_KG, acel_servicio),
    )
    casos = {nombre:retencion(masa,acel,masa_brida,centro_brida) for nombre,masa,acel in hipotesis}
    carga_axial = max(c["fuerza_diseno_una_llave_N"] for c in casos.values())+2*FUERZA_MORDAZA_N
    bloqueo = autobloqueo(carga_axial)
    cierre = [demanda_cierre(n,salida/"cierre_pinza.csv" if n==.2 else None) for n in (.2,.3,.42)]
    resultado = {
        "revision":f"AETHER-M07-{serie.upper()}", "masa_pieza_kg":MASA_CARGA_KG,
        "aceleracion_TCP_max_m_s2":acel_herramienta, "aceleracion_base_max_m_s2":acel_base,
        "pasa_criterios_calculados":all(c["pasa"] for c in casos.values()) and bloqueo["pasa_para_mu_minimo"],
        "fuerza_objetivo_por_mordaza_N":FUERZA_MORDAZA_N, "cierre":cierre,
        "cierre_y_precarga":[DURACION_CIERRE_S,DURACION_PRECARGA_S],
        "parametros_cierre":{
            "paso_husillo_m":PASO_HUSILLO_M, "relacion_correa":RELACION_CORREA,
            "eficiencia_correa":EFICIENCIA_CORREA, "resistencia_guia_N":RESISTENCIA_GUIA_N,
            "inercia_reducida_kg_m2":INERCIA_REDUCIDA_KG_M2, "carrera_mordaza_m":CARRERA_MORDAZA_M,
        },
        "motor_punto_cotejo":{"par_Nm":PAR_CATALOGO_NM,"velocidad_rpm":VELOCIDAD_CATALOGO_RPM},
        "retencion_positiva":{
            "interfaz":"Portacarga inerte con dos registros R04. Todas las reacciones se aplican conservadoramente a una sola llave.",
            "fuerza_por_friccion":False, "acople_llave_mm":PROYECCION_LLAVE_MM,
            "profundidad_cajera_mm":PROFUNDIDAD_CAJERA_MM,
            "holgura_longitud_por_lado_mm":HOLGURA_LONGITUD_MM, "holgura_ancho_por_lado_mm":HOLGURA_ANCHO_MM,
            "holgura_de_entrada_nominal_mm":(LUZ_ABIERTA_MM-LUZ_CERRADA_MM)/2-PROYECCION_LLAVE_MM,
            "factor_retencion":FACTOR_RETENCION, "factor_fluencia_minimo_exigido":FACTOR_FLUENCIA,
            "masa_brida_con_efector_kg":masa_brida, "brazo_maximo_centro_brida_mm":centro_brida,
            "origen_masa_brida":"CAD R04" if propiedades_cad.is_file() else "Hipótesis conservadora preliminar",
            "casos":casos,
        },
        "autobloqueo":bloqueo, "fuentes":FUENTES,
        "limites":[
            "Cálculo de tensión nominal y apoyo de una guía; no sustituye ensayos de fatiga, contacto y retención.",
            "Los factores de sobrecarga son comparadores de ensayo, no una declaración de conformidad.",
            "El cierre se realiza con la carga apoyada y los registros alineados. Se requiere ensayar precarga y eficiencia reales.",
            "El cálculo de choque equivale a una aceleración adicional cuasiestática de 1,5 m/s², no a una prueba de impacto.",
        ],
    }
    (salida/"dimensionamiento_pinza.json").write_text(json.dumps(resultado,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    if not resultado["pasa_criterios_calculados"]:
        raise ValueError("Cambió la capacidad de retención calculada de la interfaz R04")
    if cierre[0]["max_par_gearmotor_Nm"]>=PAR_CATALOGO_NM or cierre[0]["max_rpm_gearmotor"]>=VELOCIDAD_CATALOGO_RPM:
        raise ValueError("El ciclo de cierre R04 supera el punto de cotejo del motor")
    peor = min(casos.values(),key=lambda c:c["factor_fluencia_minimo"])
    print(f"Pinza R04 · {MASA_CARGA_KG:.2f} kg · factor mínimo {peor['factor_fluencia_minimo']:.2f} · "
          f"engrane mínimo {min(c['engrane_minimo_mm'] for c in casos.values()):.3f} mm")
    return resultado


def comprobar_accionamiento(salida):
    """En R07 el cálculo de retención se verifica con el contacto del URDF."""
    cierre = [demanda_cierre(n,salida/"cierre_pinza.csv" if n==.2 else None) for n in (.2,.3,.42)]
    datos = {
        "revision": CONFIG["revision"], "cierre": cierre,
        "alcance": "Par y velocidad durante cierre del husillo. Los impactos se cotejan en Simscape.",
        "parametros_cierre": {
            "paso_husillo_m":PASO_HUSILLO_M, "relacion_correa":RELACION_CORREA,
            "eficiencia_correa":EFICIENCIA_CORREA, "resistencia_guia_N":RESISTENCIA_GUIA_N,
            "inercia_reducida_kg_m2":INERCIA_REDUCIDA_KG_M2, "carrera_mordaza_m":CARRERA_MORDAZA_M,
        },
    }
    (salida/"dimensionamiento_pinza.json").write_text(json.dumps(datos,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    if any(c["max_par_gearmotor_Nm"]>=PAR_CATALOGO_NM or c["max_rpm_gearmotor"]>=VELOCIDAD_CATALOGO_RPM for c in cierre):
        raise ValueError("El cierre del husillo supera el punto de cotejo del motor.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--salida",type=Path,required=True)
    parser.add_argument("--trayectoria",type=Path,nargs="+")
    parser.add_argument("--solo-accionamiento",action="store_true")
    parser.add_argument("--aceleracion-base",type=float,default=CONFIG.get("maniobra_r04",{}).get(
        "frenado_m_s2",CONFIG["dimensionamiento"]["aceleracion_m_s2"]))
    args = parser.parse_args()
    if args.aceleracion_base<0:
        parser.error("la aceleración de base se indica como magnitud positiva")
    args.salida.mkdir(parents=True,exist_ok=True)
    if args.solo_accionamiento:
        comprobar_accionamiento(args.salida)
    elif args.trayectoria:
        evaluar(args.salida,args.trayectoria,args.aceleracion_base)
    else:
        parser.error("Indica --trayectoria o --solo-accionamiento.")
