"""Cotas, capacidades y envolventes analíticas de los frenos R05, sin FreeCAD."""

from math import hypot, pi, sqrt

from cad.orugas6r.geometria import G

L1=G["largo_1"]
D4=G["eje4_a_eje5"]
HOMBRO=G["hombro_z"]-334


FUENTE_PRINCIPIO_FRENO = (
    "https://www.mayr.com/produkte/dokumentationen/bremsen/"
    "roba-servostop-classic/b.8980.en_23-11-2023.pdf"
)
COEF_FRICCION_MINIMO = .25
ENTREHIERRO_MM = .25

# Radio exterior/interior del forro, radio del árbol, fuerza total y grupo local.
# Las dimensiones de catálogo no se transfieren a este diseño.
FRENOS = {
    "J2": dict(ro=52., ri=35., eje=12.5, fuerza=1800., fijo="Giro",
               movil="Hombro", centro=(0.,67.,HOMBRO), fin_eje=77., base="AR032",
               retroceso=10.5, polos=(21.,32.,45.,61.), retraso_s=.040, rampa_s=.040),
    "J3": dict(ro=45., ri=30., eje=12.5, fuerza=1500., fijo="Hombro",
               movil="Codo", centro=(L1,71.,0.), fin_eje=81., base="AB3P",
               retroceso=10.5, polos=(21.,29.,40.,53.), retraso_s=.040, rampa_s=.040),
    "J5": dict(ro=24., ri=15., eje=7.5, fuerza=360., fijo="Rollo",
               movil="Inclinacion", centro=(D4,32.5,0.), fin_eje=38., base="AR20",
               retroceso=6., polos=(11.5,14.0,22.,29.), retraso_s=.030, rampa_s=.035),
}


def especificacion():
    """Comprobación preliminar de los frenos, con parámetros de simulación."""
    datos = {}
    for junta,c in FRENOS.items():
        p0,p1,p2,p3 = c["polos"]
        r_muelle = (p2+p3)/2
        r_guia = c["ro"]+2.0 if junta!="J5" else 25.5
        radio_bobina = (p1+p2)/2
        radio_muelle = 3.2 if junta!="J5" else 2.0
        area = pi*(p1*p1-p0*p0+p3*p3-p2*p2)-6*pi*radio_muelle**2
        radio_util = (c["ro"]+c["ri"])/2000
        fuerza_magnetica = (1.25**2)*(area*1e-6)/(2*4e-7*pi)
        diametro_hilo = .45 if junta!="J5" else .32
        espiras = 265 if junta!="J5" else 245
        # La carrera usa el entrehierro de dos polos. Se presupuestan fugas
        # del 20 % y 25 % de aumento de resistencia por calentamiento.
        r_bobina = (.01724*2*pi*radio_bobina*1e-3*espiras/
                    (pi*diametro_hilo**2/4))
        amp_caliente = 24/(1.25*r_bobina)
        amp_espiras = 1.25*2*ENTREHIERRO_MM*1e-3/(4e-7*pi)*1.20
        par_bajo = 4*COEF_FRICCION_MINIMO*c["fuerza"]*radio_util
        par_alto = par_bajo*(.35/COEF_FRICCION_MINIMO)*1.10
        d, carga, brazo = (22.,250.,139.) if junta!="J5" else (10.,85.,41.)
        vm = hypot(2*32*carga*brazo/(pi*d**3),sqrt(3)*2*16*1000*par_alto/(pi*d**3))
        masa_cobre = 2*pi*radio_bobina*espiras*(pi*diametro_hilo**2/4)*8.96e-6
        datos[junta] = dict(
            par_min_Nm=par_bajo, par_estructural_superior_Nm=par_alto,
            retraso_s=c["retraso_s"], rampa_s=c["rampa_s"],
            fuerza_muelle_min_N=c["fuerza"], fuerza_por_muelle_N=c["fuerza"]/6,
            radio_forro_ext_mm=c["ro"], radio_forro_int_mm=c["ri"],
            mu_minimo=COEF_FRICCION_MINIMO, caras=4, tension_liberacion_V=24,
            radio_guia_mm=r_guia, radio_muelles_mm=r_muelle,
            b_objetivo_T=1.25, area_polos_util_mm2=area, masa_cobre_kg=masa_cobre,
            diametro_resistente_mm=d, fuerza_transversal_envolvente_N=carga,
            brazo_flexion_mm=brazo, von_mises_envolvente_MPa=vm,
            factor_fluencia=750/vm,
            fuerza_liberacion_ideal_N=fuerza_magnetica,
            fuerza_liberacion_proyectada_N=.70*fuerza_magnetica,
            espiras=espiras, diametro_hilo_mm=diametro_hilo,
            resistencia_20C_ohm=r_bobina,
            potencia_caliente_W=24*amp_caliente,
            potencia_retencion_pwm_W=24*amp_caliente*.30**2,
            corriente_pulso_caliente_A=amp_caliente,
            corriente_mantenimiento_propuesta_A=.30*amp_caliente,
            pulso_liberacion_propuesto_s=.15,
            nivel_termico="El PWM de mantenimiento se condiciona a confirmar el entrehierro cerrado y la fuerza; validar temperatura e inductancia en banco.",
            amp_espiras_caliente=espiras*amp_caliente,
            amp_espiras_estimadas_necesarias=amp_espiras,
            estado="Diseño analítico. Par mínimo y latencia sujetos a ensayo.",
        )
        if (espiras*amp_caliente < amp_espiras or
                .70*fuerza_magnetica < 1.10*c["fuerza"] or 750/vm < 3):
            raise ValueError(f"{junta}: no cumple la envolvente mecánica/electromagnética")
    return datos

