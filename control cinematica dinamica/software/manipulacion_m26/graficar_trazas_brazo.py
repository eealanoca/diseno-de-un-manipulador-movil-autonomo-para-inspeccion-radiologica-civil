"""Grafica referencia, dinámica y alturas comprobadas de la maniobra M26."""

from argparse import ArgumentParser
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.ticker import FuncFormatter, MaxNLocator
import numpy as np


TINTA = "#263646"
MEDIDA = "#16798a"
REFERENCIA = "#9b5713"
REACCION = "#285a79"
PIEZA = "#a05c20"
AGARRE = "#d9e9e9"


def leer(path):
    return np.genfromtxt(path, names=True, delimiter=",", encoding="utf-8")


def decimal(numero, decimales):
    return f"{numero:.{decimales}f}".replace(".", ",").replace("-", "−")


def encuadrar(ax, t, toma, deposito):
    ax.set_axisbelow(True)
    ax.set_xlim(t[0], t[-1])
    ax.axvspan(toma, deposito, facecolor=AGARRE, alpha=.55, linewidth=0, zorder=0)
    ax.grid(axis="y", color="#dce5ea", linewidth=.65)
    ax.yaxis.set_major_locator(MaxNLocator(nbins=3))
    ax.yaxis.set_major_formatter(FuncFormatter(lambda x, _: f"{x:g}".replace(".", ",").replace("-", "−")))
    ax.xaxis.set_major_locator(MaxNLocator(nbins=5, integer=True))
    for nombre in ("bottom", "left"):
        ax.spines[nombre].set_color("#788894")


def cabecera(ax, titulo, claves=()):
    ax.set_axis_off()
    ax.text(0, .50, titulo, fontsize=11.2, fontweight="bold", va="center")
    if claves:
        ax.legend(handles=claves, loc="center right", frameon=False, fontsize=8.7,
                  handlelength=2.7, ncol=len(claves), borderaxespad=0.)


def graficar(estudio):
    carpeta = estudio / "brazo"
    modelo = json.loads((carpeta / "multibody_brazo.json").read_text(encoding="utf-8"))
    resumen = json.loads((carpeta / "resumen_brazo.json").read_text(encoding="utf-8"))
    if resumen.get("exito") is not True or modelo.get("piloto") is not False:
        raise ValueError("La lámina requiere una traza final de Simscape verificada.")
    referencia = leer(carpeta / "referencias_brazo.csv")
    medido = leer(carpeta / "multibody_brazo.csv")
    traza = leer(carpeta / "traza_brazo.csv")
    t = medido["t_s"]
    for sellos in (referencia["t_s"], traza["t_s"]):
        np.testing.assert_allclose(sellos, t, atol=1.e-8, rtol=0.)
    toma = float(resumen["t_agarre_s"])
    deposito = float(resumen["t_deposito_s"])
    if not t[0] < toma < deposito < t[-1]:
        raise ValueError("Las transiciones geométricas deben caer dentro de la maniobra.")

    for archivo in Path("/usr/share/fonts/truetype/msttcorefonts").glob("Times_New_Roman*.ttf"):
        font_manager.fontManager.addfont(str(archivo))
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif", "DejaVu Serif"],
                         "font.size": 9.2, "pdf.fonttype": 42, "mathtext.fontset": "stix", "text.color": TINTA,
                         "axes.labelcolor": TINTA, "axes.titlecolor": TINTA, "axes.spines.top": False,
                         "axes.spines.right": False, "xtick.color": TINTA, "ytick.color": TINTA})
    fig = plt.figure(figsize=(8.15, 7.10))
    malla = fig.add_gridspec(7, 3, height_ratios=(.24, 1, 1, .24, 1, 1, 1.66), hspace=.57, wspace=.41,
                             left=.084, right=.981, top=.97, bottom=.104)
    leyenda_q = (Line2D([], [], color=REFERENCIA, linestyle="--", linewidth=1.4, label="Referencia"),
                 Line2D([], [], color=MEDIDA, linewidth=1.35, label="Medición Simscape"))
    cabecera(fig.add_subplot(malla[0, :]), "A  Posición articular [°]", leyenda_q)
    cabecera(fig.add_subplot(malla[3, :]), "B  Par de reacción [N·m]")
    for j in range(1, 7):
        fila, col = divmod(j - 1, 3)
        axq = fig.add_subplot(malla[fila + 1, col])
        axt = fig.add_subplot(malla[fila + 4, col])
        for ax in (axq, axt):
            encuadrar(ax, t, toma, deposito)
            ax.tick_params(axis="x", labelbottom=fila == 1, labelsize=8.1, length=2., pad=1.8)
        qref = referencia[f"q{j}_rad"]
        q = medido[f"q{j}_rad"]
        emax = float(np.max(np.abs(q - qref))) * 1000.
        axq.plot(t, np.degrees(q), color=MEDIDA, linewidth=1.65)
        axq.plot(t, np.degrees(qref), color=REFERENCIA, linestyle="--", linewidth=.90)
        if np.ptp(q) < 1.e-8:
            angulo = np.degrees(q[0])
            axq.set_ylim(angulo - .20, angulo + .20)
        axq.set_title(f"J{j}", loc="left", fontsize=9.6, pad=1.5)
        axq.set_title(f"Error máx. {decimal(emax, 3)} mrad", loc="right", fontsize=8.3, pad=1.5)

        par = medido[f"tau{j}_Nm"]
        axt.plot(t, par, color=REACCION, linewidth=1.25)
        axt.set_title(f"J{j}", loc="left", fontsize=9.6, pad=1.5)
        axt.set_title(f"Pico |τ| {decimal(np.max(np.abs(par)), 2)}", loc="right", fontsize=8.3, pad=1.5)

    axz = fig.add_subplot(malla[6, :])
    encuadrar(axz, t, toma, deposito)
    axz.plot(t, traza["tcp_z_m"], color=MEDIDA, linewidth=1.75, label="TCP reconstruido por DH")
    axz.plot(t, traza["objeto_z_m"], color=PIEZA, linestyle="--", linewidth=1.35, label="Centro del cupón reconstruido")
    for instante, evento, desplazamiento, alineacion in ((toma, "Cierre", -6, "right"),
                                                          (deposito, "Apertura", 6, "left")):
        y = traza["objeto_z_m"][np.argmin(abs(t - instante))]
        axz.axvline(instante, color="#637887", linestyle=":", linewidth=.95, zorder=1)
        axz.scatter([instante], [y], s=18, marker="o", color=PIEZA, edgecolors="white", linewidths=.45, zorder=4)
        axz.annotate(f"{evento}  {decimal(instante, 2)} s", (instante, y), xytext=(desplazamiento, -10),
                     textcoords="offset points", fontsize=8.4, ha=alineacion, va="top", color="#405667")
    axz.set_title("C  Altura en el marco del recinto", loc="left", fontsize=11.2, fontweight="bold", pad=5.)
    axz.set_ylabel("Altura [m]")
    axz.set_xlabel("Tiempo desde la detención de la base [s]")
    axz.legend(loc="lower right", bbox_to_anchor=(1., 1.015), ncol=2, frameon=False, fontsize=8.25,
               borderaxespad=0., columnspacing=1.1)
    fig.text(.084, .037, "Movimiento prescrito en Simscape. El sombreado indica la unión ideal del cupón.",
             fontsize=8.7, color="#43596b")
    fig.savefig(estudio / "figura_trazas_brazo_m26.pdf", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("estudio", type=Path)
    graficar(parser.parse_args().estudio)
