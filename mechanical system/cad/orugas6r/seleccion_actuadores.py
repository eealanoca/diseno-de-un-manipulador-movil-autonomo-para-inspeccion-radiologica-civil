"""Coteja requisitos mecánicos y referencias OEM con exportaciones de la revisión."""

import argparse
import csv
from hashlib import sha256
import json
from math import pi
from pathlib import Path


def verificar(salida, catalogo, serie="R03"):
    def leer(nombre):
        return json.loads((salida/nombre).read_text(encoding="utf-8"))

    s=serie.lower()
    d=leer(f"simulacion_{s}.json")
    c=leer("dimensionamiento_pinza.json")
    contenido_catalogo=catalogo.read_bytes()
    referencias=json.loads(contenido_catalogo)["referencias"]
    f=d["factor_servicio_par"]
    peor=max(d["traccion"]["par_giro_por_oruga_Nm"].values())
    if serie in ("R04","R05","R06","R07"):
        transporte=leer(f"transporte_{s}.json")
        peor=max(peor,transporte["par_pico_por_oruga_Nm"])
    resultados={}
    for id_,r in referencias.items():
        if id_=="Pinza":
            par=max(x["max_par_gearmotor_Nm"] for x in c["cierre"])
            rpm=max(x["max_rpm_gearmotor"] for x in c["cierre"])
            nominal=r["par_punto_eficiencia_Nm"]
            vel=r["rpm_punto_eficiencia"]
            rms=None
        elif id_.startswith("OG"):
            par=peor
            rpm=d["traccion"]["rpm_pico"] if serie=="R03" else transporte["rpm_pico"]
            nominal=r["par_nominal_Nm"]
            vel=r["rpm_nominal_24V"]
            rms=None
        else:
            i=int(id_[1:])-1
            banco=d.get("orientacion_banco",d)
            par=max(d["pares_pico_Nm"][i],banco["pares_pico_Nm"][i])
            rms=d["pares_rms_Nm"][i]
            rpm=max(d["velocidades_pico_rpm"][i],banco["velocidades_pico_rpm"][i])
            nominal=r["par_nominal_Nm"]
            vel=r["rpm_nominal_24V"]
        resultados[id_]={"referencia":r["referencia"],"step":r["step"],
                "par_pico_Nm":par,"par_rms_Nm":rms,"par_diseño_Nm":f*par,
                "rpm_pico":rpm,"par_cotejo_Nm":nominal,"rpm_cotejo":vel,
                "utilizacion_par":f*par/nominal,"utilizacion_rpm":rpm/vel,
                "pasa_cotejo":f*par<=nominal and rpm<=vel}
    par_m=peor*f
    verificaciones={"eje_oruga_torsion_MPa_D20":16*par_m/(pi*.02**3)*1e-6,
        "chaveta_oruga_corte_MPa_una_chaveta_3x5":par_m/(.011*.003*.005)*1e-6,
        "chaveta_oruga_aplastamiento_MPa_area_5x2":par_m/(.011*.005*.002)*1e-6,
        "rotor_oruga_fuerza_media_por_tornillo_N_6":par_m/(6*.0125),
        "pinza_diferencia_max_tensiones_N":max(x["diferencia_tension_correa_N"] for x in c["cierre"])}
    salida_json={"revision":d["revision"],"factor_servicio":f,
                 "catalogo_sha256":sha256(contenido_catalogo).hexdigest(),"resultados":resultados,
                 "comprobaciones_basicas":verificaciones}
    (salida/f"seleccion_{s}.json").write_text(json.dumps(salida_json,ensure_ascii=False,indent=2)+"\n")
    with (salida/f"seleccion_{s}.csv").open("w",encoding="utf-8",newline="") as archivo:
        claves=list(next(iter(resultados.values())))
        w=csv.writer(archivo)
        w.writerow(["canal",*claves])
        w.writerows([[c,*(r[k] for k in claves)] for c,r in resultados.items()])
    fuera=[c for c,r in resultados.items() if not r["pasa_cotejo"]]
    if fuera:
        raise ValueError("Se requiere otra referencia o caso de operación para "+", ".join(fuera))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--catalogo",type=Path)
    p.add_argument("--serie",choices=("R03","R04","R05","R06","R07"),default="R03")
    a=p.parse_args()
    nombre="actuadores.json" if a.serie=="R03" else "actuadores_r04.json"
    verificar(a.salida,a.catalogo or Path(__file__).with_name(nombre),a.serie)
