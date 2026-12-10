"""Compara velocidad y recorrido tras el corte de la tracción."""

import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


CASOS = (
    ("bajada_nominal", "Bajada nominal", "#006c77"),
    ("subida_nominal", "Subida nominal", "#6b4c9a"),
    ("bajada_cierre_lento", "Bajada con cierre lento", "#9b5c12"),
    ("bajada_fallo_un_freno", "Un freno operativo", "#9d2e36"),
    ("bajada_baja_adherencia", "Adherencia insuficiente", "#525761"),
)


def graficar(directorio):
    figura, (velocidad, recorrido) = plt.subplots(2, 1, sharex=True, figsize=(8.2, 6.1), layout="constrained")
    for codigo, nombre, color in CASOS:
        with (directorio / f"pendiente_{codigo}_r06.csv").open(newline="", encoding="utf-8") as archivo:
            datos = [fila for fila in csv.DictReader(archivo) if float(fila["t_s"]) <= 2.]
        tiempo = [float(fila["t_s"]) for fila in datos]
        velocidad.plot(tiempo, [float(fila["v_m_s"]) for fila in datos], label=nombre, color=color, lw=1.8)
        recorrido.plot(tiempo, [float(fila["x_m"]) for fila in datos], color=color, lw=1.8)
    velocidad.set(ylabel="Velocidad longitudinal [m/s]")
    recorrido.set(xlabel="Tiempo desde el corte [s]", ylabel="Recorrido desde el corte [m]", xlim=(0, 2))
    for eje in (velocidad, recorrido):
        eje.grid(alpha=.24)
    velocidad.legend(loc="center right", frameon=False, fontsize=8.5)
    figura.savefig(directorio / "pendiente_r06.png", dpi=175)
    plt.close(figura)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directorio", type=Path)
    graficar(parser.parse_args().directorio)
