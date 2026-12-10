"""Cribado de fluencia de los accionamientos, los apoyos y los perfiles R04."""

import argparse
import json
from math import hypot, pi, sqrt
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))
from cad.fase7.fem import resolver
from cad.orugas6r.geometria import CONFIG


def comprobar(carpeta, ccx):
    def leer(nombre):
        return json.loads((carpeta/nombre).read_text())

    mision = leer("mision_r04.json")
    bruto = leer("transporte_r04.json")
    prueba = mision["comparacion_sobrecargas"]
    reaccion = max(max(c["fuerzas_resultantes_juntas_N"]) for c in prueba.values())
    if reaccion>250 or bruto["masa_estiba_kg"]>40:
        raise ValueError("El conjunto excede la envolvente de fuerzas usada en resistencia.")

    factor = CONFIG["carga_r04"]["factor_fluencia"]
    t = 48000.    # Capacidad nominal del motor; N mm.
    f = 250.     # Envolvente para los ejes y perfiles; N.
    d = 18.      # Diámetro resistente efectivo en el chavetero; mm.
    flexion = 2*32*f*139/(pi*d**3)
    torsion = 2*16*t/(pi*d**3)
    resultante = hypot(40*9.80665,24800/57.53)+24800/197
    cuna_f = prueba["estatica"]["masa_kg"]*9.80665
    cotas = {
        "arbol_acero_42CrMo4": (hypot(flexion,sqrt(3)*torsion),750),
        "tornillos_rotor_M4": (sqrt(3)*t/(6*14*pi*(2.92/2)**2),640),
        "tornillos_estator_M3": (sqrt(3)*t/(8*44.5*pi*(2.8/2)**2),640),
        "chaveta_codo_corte": (sqrt(3)*t/(12.5*8*32),205),
        "chaveta_codo_aplastamiento": (t/(12.5*3.5*32),205),
        "anclaje_oruga_M5": (sqrt(3)*resultante/14.2,640),
        "pared_oruga_aplastamiento": (resultante/(4*5),240),
        "cuna_perfil": (cuna_f*79.7*8/3338.7,115),
        "cuna_asiento_un_lado": (6*cuna_f*52/(20*4**2),115),
    }
    verificaciones={caso:dict(tension_MPa=s,limite_adoptado_MPa=limite,factor=limite/s)
                    for caso,(s,limite) in cotas.items()}
    perfiles = leer("perfiles_r04.json")
    simulaciones = {}
    for id_,eje,direccion in (("AR10",0,2),("AR16",0,2),("SU03",2,0)):
        caso = dict(eje=eje,direccion=direccion,fuerza=-f,momento=t,signo_cupla=1)
        niveles = (8.,5.,3.8,2.5,2.0) if id_=="SU03" else (8.,5.,3.8)
        mallas = [resolver(id_,h,carpeta,ccx,caso,perfiles[id_]) for h in niveles]
        fina, media = mallas[-1],mallas[-2]
        delta = abs(fina["flecha_fem_mm"]/media["flecha_fem_mm"]-1)
        simulaciones[id_] = dict(carga=caso,mallas=mallas,cambio_relativo_flecha=delta)
    pasa = min(v["factor"] for v in verificaciones.values())>=factor and all(
        v["mallas"][-1]["factor_fluencia_interior"]>=factor and v["cambio_relativo_flecha"]<.05
        for v in simulaciones.values())
    reporte = dict(revision=mision["revision"],factor_fluencia_requerido=factor,
        fuerza_envolvente_N=f,fuerza_maxima_calculada_N=reaccion,casos_nominales=verificaciones,
        perfiles_FEM=simulaciones,pasa=bool(pasa))
    (carpeta/"esfuerzos_r04.json").write_text(json.dumps(reporte,ensure_ascii=False,indent=2)+"\n")
    for clave,valor in verificaciones.items():
        print(clave,round(valor["tension_MPa"],2),round(valor["factor"],2))
    if not pasa:
        raise ValueError("La comprobación de resistencia de R04 requiere revisión.")


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--ccx",required=True)
    a = p.parse_args()
    comprobar(a.salida.resolve(),a.ccx)
