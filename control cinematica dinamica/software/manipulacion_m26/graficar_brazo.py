"""Lámina académica del movimiento 6R medido en Simscape."""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager, pyplot as plt
import numpy as np

from planificar_brazo import FASES, SALIDA, leer_json
from verificar_brazo import leer_csv


def graficar(salida):
    datos = leer_csv(salida / "multibody_brazo.csv")
    escena = leer_json(salida / "escena.json")
    resumen = leer_json(salida / "resumen_brazo.json")
    t = datos["t_s"]
    fuente = Path("/usr/share/fonts/truetype/msttcorefonts")
    for archivo in fuente.glob("Times_New_Roman*.ttf"):
        font_manager.fontManager.addfont(str(archivo))
    plt.rcParams.update({"font.family": ["Times New Roman", "Liberation Serif"],
                         "font.size": 10, "mathtext.fontset": "stix", "pdf.fonttype": 42,
                         "axes.spines.top": False, "axes.spines.right": False})
    colores = ["#225673", "#9a442c", "#297263", "#73568c", "#80601c", "#5f6b75"]
    fig, ejes = plt.subplots(3, 1, sharex=True, figsize=(6.8, 4.55))
    axq, axv, axp = ejes
    tramo_agarre = escena["fase_y_tiempos_s"]["tomar"][1]
    tramo_suelta = escena["fase_y_tiempos_s"]["depositar"][1]
    for ax in ejes:
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#dce3e9", linewidth=.55)
        ax.axvspan(tramo_agarre, tramo_suelta, color="#dbe9e8", alpha=.63, linewidth=0)
        for fase in FASES:
            inicio = escena["fase_y_tiempos_s"][fase][0]
            if inicio > 0:
                ax.axvline(inicio, linestyle=":", color="#8d969b", linewidth=.55)
    for j, color in enumerate(colores, 1):
        leg = f"J{j}"
        estilo = (0, (3, 2)) if j in (4, 6) else "-"
        axq.plot(t, np.degrees(datos[f"q{j}_rad"]), color=color, linewidth=1.2,
                 linestyle=estilo, label=leg)
        axv.plot(t, datos[f"qd{j}_rad_s"], color=color, linewidth=1.1, linestyle=estilo)
        axp.plot(t, abs(datos[f"tau{j}_Nm"]) / resumen["limites_par_Nm"][j - 1],
                 color=color, linewidth=1.2, linestyle=estilo)
    axq.set(ylabel="Posición [°]", xlim=(t[0], t[-1]))
    axv.set(ylabel="Velocidad [rad/s]", ylim=(-.52, .52))
    for lim in (-.48, .48):
        axv.axhline(lim, color="#8b5151", linewidth=.65, linestyle="--")
    axp.axhline(1., color="#8b5151", linewidth=.8, linestyle="--")
    axp.set(ylabel=r"Par relativo $|\tau| / \tau_{\rm lim}$", xlabel="Tiempo desde la detención [s]", ylim=(0, 1.06))
    axq.legend(loc="upper center", bbox_to_anchor=(.5, 1.37), ncol=6, frameon=False)
    fig.text(.965, .96, "Área sombreada · cupón sujeto", ha="right", color="#426075", fontsize=9)
    fig.subplots_adjust(left=.14, right=.985, hspace=.12, top=.88, bottom=.105)
    fig.savefig(salida / "curvas_brazo_m26.pdf", dpi=190)
    plt.close(fig)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--salida", type=Path, default=SALIDA)
    graficar(cli.parse_args().salida)
