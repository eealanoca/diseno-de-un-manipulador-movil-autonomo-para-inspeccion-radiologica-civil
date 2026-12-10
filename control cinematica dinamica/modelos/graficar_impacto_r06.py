"""Traza la reacción con la mesa y la demanda de retención medida en Simscape."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D


def graficar(directorio, serie):
    if serie == "r07":
        plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif", "DejaVu Serif"],
                             "mathtext.fontset": "stix"})
    resultado = json.loads((directorio / f"resumen_simscape_impacto_{serie}.json").read_text())
    etiquetas_r07 = json.loads((Path(__file__).resolve().parents[2] / "cad/orugas6r/etiquetas_impacto_r07.json").read_text(encoding="utf-8"))
    nombres = {
        "referencia_sin_impacto": "Descenso de referencia",
        "mesa_nominal": "Contacto nominal",
        "mesa_complaciente": "Mesa más flexible, cierre lento",
        "mesa_rigida": "Mesa más rígida, cierre lento",
    }
    colores = ["#486280", "#087f83", "#bb561d", "#8562a8", "#a92132"]
    asiento = resultado.get("asiento")
    cantidad = 3 if asiento else 2
    grafica, ejes = plt.subplots(cantidad, 1, sharex=True, figsize=(8.5, 3.2 * cantidad), layout="constrained")
    contacto, llaves = ejes[:2]
    leyenda = []
    for i, caso in enumerate(resultado["casos"]):
        escenario = caso["escenario"]
        if escenario in ("paso_fino", "malla_fina"):
            continue
        etiqueta = nombres[escenario]
        if escenario == "mesa_nominal":
            etapa = "cerca de la mesa" if caso["caso"] == "corte_cerca_del_apoyo" else "cierre lento"
            etiqueta = f"{etiqueta}, {etapa}"
        if serie == "r07":
            etiqueta = etiquetas_r07[f"{caso['caso']}/{escenario}"]
        archivo = f"impacto_{caso['caso']}_{escenario}_{serie}.csv"
        with (directorio / archivo).open(newline="", encoding="utf-8") as entrada:
            filas = list(csv.DictReader(entrada))
        t = [float(f["t_s"]) * 1000 for f in filas]
        normal = [sum(float(f[n]) for n in ("normal_mesa_I_N", "normal_mesa_D_N", "normal_mesa_carga_N"))
                  for f in filas]
        contacto.plot(t, normal, color=colores[i], lw=1.45)
        if asiento:
            variable = "utilizacion_retencion" if "utilizacion_retencion" in filas[0] else "equivalente_llave_N"
            ejes[2].plot(t, [float(f["asiento_N"]) for f in filas], color=colores[i], lw=1.45)
        else:
            variable = "equivalente_llave_N"
        llaves.plot(t, [float(f[variable]) for f in filas], color=colores[i], lw=1.45)
        leyenda.append(Line2D([0], [0], color=colores[i], lw=1.45, label=etiqueta))
    umbrales = resultado["interfaz"]
    if variable == "utilizacion_retencion":
        llaves.axhline(1, color="#333333", lw=1, ls="--", label="Límite de diseño")
        llaves.set(ylabel="Utilización de la retención")
    else:
        for limite, nombre, estilo in (("fuerza_admisible_N", "Límite de diseño del conjunto", "--"),
                                      ("umbral_fluencia_o_engrane_N", "Umbral calculado de fluencia o engrane", ":")):
            llaves.axhline(umbrales[limite], color="#333333", lw=1, ls=estilo, label=nombre)
        llaves.set(ylabel="Fuerza equivalente en una llave [N]")
    if asiento:
        ejes[2].axhline(asiento["fuerza_admisible_N"], color="#333333", lw=1, ls="--",
                         label="Límite de diseño total")
        ejes[2].legend(loc="upper right", bbox_to_anchor=(1, .93), frameon=False, fontsize=8)
        ejes[2].set(ylabel="Reacción del asiento [N]")
    contacto.legend(handles=leyenda, loc="upper right", frameon=False, fontsize=8)
    llaves.legend(loc="upper right", frameon=False, fontsize=8)
    contacto.set(ylabel="Reacción normal de la mesa [N]")
    ejes[-1].set(xlim=(0, 250), xlabel="Tiempo desde el corte [ms]")
    for eje in ejes:
        eje.grid(alpha=.23)
    grafica.savefig(directorio / f"impacto_{serie}.png", dpi=175)
    plt.close(grafica)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directorio", type=Path)
    parser.add_argument("--serie", default="R06")
    opciones = parser.parse_args()
    graficar(opciones.directorio, opciones.serie.lower())
