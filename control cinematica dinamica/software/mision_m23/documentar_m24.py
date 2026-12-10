"""Compone los resultados de dosis del anexo a partir de la verificación M24."""

import argparse
import json
from pathlib import Path


NOMBRES = {
    "cruce_cercano": "Cruce cercano",
    "cruce_anticipado": "Cruce anticipado",
    "presupuesto_reducido": "Reserva reducida",
}


def numero(valor, decimales=2):
    if valor is None:
        return "—"
    return f"{valor:.{decimales}f}".replace(".", ",")


def desenlace(caso):
    if caso.get("t_inspeccion_s") is not None:
        return f"Inspección a {numero(caso['t_inspeccion_s'], 1)} s"
    motivo = str(caso.get("motivo_final") or "")
    if "reserva_insuficiente" in motivo and caso.get("t_retorno_s") is not None:
        return f"Retirada por dosis a {numero(caso['t_retorno_s'], 1)} s"
    if caso.get("t_retorno_s") is not None:
        return f"Regreso a partir de {numero(caso['t_retorno_s'], 1)} s"
    return f"Ensayo hasta {numero(caso['t_final_s'], 1)} s"


def tabla(casos, claves):
    lineas = [
        r"\begin{table}[!htbp]",
        r"\centering",
        r"\caption{Lectura máxima de la sonda y dosis acumulada de cámara en los ensayos de recorrido.}",
        r"\label{tab:m24-lecturas}",
        r"\begin{tabularx}{\linewidth}{@{}lXrrr@{}}",
        r"\toprule",
        r"Caso & Evento & Pico [Sv/h] & Cota [Gy(Si)] & Presup. [Gy(Si)] \\",
        r"\midrule",
    ]
    for clave in claves:
        caso = casos[clave]
        campos = (NOMBRES[clave], desenlace(caso),
                  numero(caso["lectura_max_Sv_h"]), numero(caso["cota_camara_final_Gy"], 3),
                  numero(caso["presupuesto_camara_Gy"]))
        lineas.append(" & ".join(campos) + r" \\")
    lineas.extend((
        r"\bottomrule",
        r"\end{tabularx}",
        r"\notaFuente{Elaboración propia con la traza de dosimetría de ROS~2.}",
        r"\end{table}",
    ))
    for clave in claves:
        caso = casos[clave]
        if caso.get("cota_camara_inspeccion_Gy") is not None:
            lineas.append(f"En la inspección, la cota acumulada de cámara alcanzó "
                          f"{numero(caso['cota_camara_inspeccion_Gy'], 3)}~Gy(Si).")
        if (prevision := caso.get("prevision_siguiente_tramo_retorno_pct", {}).get("rapida")) is not None:
            lineas.append(f"En {NOMBRES[clave].lower()}, el siguiente tramo a 0,46~m/s "
                          f"alcanzó una previsión de {numero(prevision, 1)}~\\% del presupuesto rector.")
        if caso.get("fase_final") == 8 and caso.get("error_base_m") is not None:
            lineas.append(f"El caso de {NOMBRES[clave].lower()} volvió a la base "
                          f"a los {numero(caso['t_final_s'], 1)}~s con un error de "
                          f"{numero(1000 * caso['error_base_m'])}~mm.")
    return "\n".join(lineas) + "\n"


if __name__ == "__main__":
    argumentos = argparse.ArgumentParser(description=__doc__)
    argumentos.add_argument("resumen", type=Path)
    argumentos.add_argument("salida", type=Path)
    argumentos.add_argument("casos", nargs="+", choices=tuple(NOMBRES))
    args = argumentos.parse_args()
    data = json.loads(args.resumen.read_text(encoding="utf-8"))
    args.salida.write_text(tabla(data, args.casos), encoding="utf-8")
