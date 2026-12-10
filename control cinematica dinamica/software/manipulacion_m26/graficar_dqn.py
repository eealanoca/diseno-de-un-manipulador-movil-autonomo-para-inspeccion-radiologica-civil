"""Lámina reproducible de aprendizaje y contraste pareado del agente M26."""

from argparse import ArgumentParser
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter
import numpy as np


COLORES = ("#00788b", "#9b5713", "#5f468a")
DQN = "#00788b"
CONTROL = "#9b5713"
TINTA = "#263646"


def leer_csv(archivo):
    with archivo.open(encoding="utf-8", newline="") as entrada:
        return list(csv.DictReader(entrada))


def curvas(ax, filas, semillas, campo):
    ventana = 40
    for i, semilla in enumerate(semillas):
        registros = [f for f in filas if int(f["semilla_red"]) == semilla and f[campo] != ""]
        x = np.array([int(f["episodio"]) for f in registros])
        y = np.array([float(f[campo]) for f in registros])
        ax.plot(x, y, color=COLORES[i % len(COLORES)], alpha=.13, linewidth=.65)
        n = min(ventana, len(x))
        media = np.convolve(y, np.ones(n) / n, mode="valid")
        ax.plot(x[n - 1:], media, color=COLORES[i % len(COLORES)], linewidth=1.35, label=f"Semilla {semilla}")
    ax.set_xlabel("Episodio de entrenamiento")


def comparar_exito(ax, metricas):
    categorias = ("total", "sin_interferencia", "con_interferencia")
    x = np.arange(len(categorias))
    for nombre, clave, color, delta in (("Doble DQN", "dqn_elegido", DQN, -.18),
                                        ("Convencional", "convencional", CONTROL, .18)):
        datos = [metricas[clave][c] for c in categorias]
        medias = np.array([d["fraccion_exito"] for d in datos])
        intervalos = np.array([d["ic95_wilson"] for d in datos]).T
        barras = ax.bar(x + delta, medias, width=.32, color=color, alpha=.83, label=nombre, zorder=3)
        ax.errorbar(x + delta, medias, yerr=np.maximum(0., np.stack((medias - intervalos[0], intervalos[1] - medias))),
                    capsize=2.5, color=TINTA, linewidth=.85, linestyle="none", zorder=4)
        for centro, valor, dato in zip(barras, medias, datos, strict=True):
            ax.text(centro.get_x() + centro.get_width() / 2, valor + .045,
                    f'{dato["exitos"]}/{dato["episodios"]}', ha="center", fontsize=8)
    ax.set_xticks(x, ("Total", "Sin interferencia", "Con interferencia"))
    ax.yaxis.set_major_formatter(PercentFormatter(1.))
    ax.set_ylim(0, 1.16)
    ax.set_ylabel("Tareas terminadas")


def comparar_pasos(ax, ensayos, semilla):
    for nombre, metodo, color in (("Doble DQN", "doble_dqn", DQN),
                                  ("Convencional", "convencional", CONTROL)):
        pasos = sorted(int(f["pasos"]) for f in ensayos
                       if f["metodo"] == metodo and f["exito"] == "True"
                       and (f["semilla_red"] == "" or int(f["semilla_red"]) == semilla))
        if pasos:
            ax.step([pasos[0], *pasos], np.arange(len(pasos) + 1) / len(pasos), where="post",
                    color=color, linewidth=1.4, label=nombre)
    ax.yaxis.set_major_formatter(PercentFormatter(1.))
    ax.set_xlabel("Acciones por tarea terminada")
    ax.set_ylabel("Frecuencia acumulada")


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("estudio", type=Path)
    carpeta = cli.parse_args().estudio
    metricas = json.loads((carpeta / "metricas_dqn_m26.json").read_text(encoding="utf-8"))
    entrenamiento = leer_csv(carpeta / "entrenamiento_dqn_m26.csv")
    ensayos = leer_csv(carpeta / "ensayos_dqn_m26.csv")
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif", "DejaVu Serif"],
                         "font.size": 9, "axes.titlesize": 11, "pdf.fonttype": 42, "lines.antialiased": True,
                         "axes.labelcolor": TINTA, "axes.titlecolor": TINTA, "text.color": TINTA,
                         "xtick.color": TINTA, "ytick.color": TINTA})
    fig, ejes = plt.subplots(2, 2, figsize=(8.2, 4.8), constrained_layout=True)
    a, b, c, d = ejes.flat
    for ax in ejes.flat:
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.spines["bottom"].set_color("#70808b")
        ax.spines["left"].set_color("#70808b")
        ax.grid(axis="y", color="#dfe6eb", linewidth=.65, zorder=0)
    semillas = metricas["semillas_optimizador"]
    curvas(a, entrenamiento, semillas, "retorno")
    a.set_title("A  Retorno por episodio", loc="left", fontweight="bold")
    a.set_ylabel("Recompensa acumulada")
    a.legend(loc="lower right", fontsize=7.5, frameon=False, ncol=3, columnspacing=.8)
    curvas(b, entrenamiento, semillas, "perdida_huber")
    b.set_title("B  Error de diferencia temporal", loc="left", fontweight="bold")
    b.set_ylabel("Pérdida de Huber")
    comparar_exito(c, metricas)
    c.set_title("C  Éxito en casos reservados e IC del 95 %", loc="left", fontweight="bold")
    c.legend(loc="upper center", bbox_to_anchor=(.5, -.12), ncol=2, frameon=False, fontsize=8)
    comparar_pasos(d, ensayos, metricas["semilla_elegida_validacion"])
    d.set_title("D  Distribución de acciones para terminar", loc="left", fontweight="bold")
    d.legend(loc="lower right", frameon=False, fontsize=8)
    fig.savefig(carpeta / "figura_metricas_dqn_m26.pdf", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    main()
