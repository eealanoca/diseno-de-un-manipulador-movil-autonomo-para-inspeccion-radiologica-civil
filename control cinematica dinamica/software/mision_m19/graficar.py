"""Grafica el presupuesto de dosis, la retirada y la pérdida de lectura registrada."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
import numpy as np

from analizar import CASOS, leer_tabla, numero


TINTA = "#183346"
AZUL = "#215d9a"
AMBAR = "#a25420"
TURQUESA = "#16766f"


def columna(filas, clave):
    return np.asarray([numero(f[clave]) for f in filas], dtype=float)


def evento(filas, clave, valor):
    return float(next(f["t_s"] for f in filas if f[clave] == valor))


def dibujar(estudios, salida):
    nominal, reducida, retorno = [leer_tabla(estudios / caso[2] / f"registro_ros_{caso[3]}.csv")
                                 for caso in CASOS]
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif"],
                         "font.size": 10, "text.color": TINTA, "axes.labelcolor": TINTA,
                         "axes.spines.top": False, "axes.spines.right": False})
    fig, ejes = plt.subplots(3, 1, figsize=(6.5, 6.45), layout="constrained")

    e = ejes[0]
    t = columna(nominal, "t_s")
    cota = columna(nominal, "cota_camara_Gy")
    reserva = columna(nominal, "retorno_camara_Gy")
    e.set_title("Inspección nominal", loc="left", fontweight="bold")
    e.plot(t, cota, color=AZUL, label="Cota acumulada")
    e.plot(t, cota + reserva, color=TURQUESA, label="Cota y reserva de vuelta")
    cfg = json.loads((estudios / CASOS[0][2] / "parametros.json").read_text(encoding="utf-8"))
    presupuesto = cfg["dosis"]["presupuesto_Gy"]["camara"]
    e.axhline(presupuesto, color=TINTA, linestyle="--", label="Presupuesto de cámara")
    e.axvline(evento(nominal, "motivo", "inspeccion_completada"), color=AMBAR, linestyle=":")
    e.set(xlim=(0, 127), ylim=(0, 1.24 * presupuesto), ylabel="Dosis [Gy(Si)]")
    e.legend(loc="upper left", ncol=3, fontsize=8.9, facecolor="white", edgecolor="none", framealpha=1.)

    e = ejes[1]
    t = columna(reducida, "t_s")
    previsto = 100 * columna(reducida, "utilizacion_proximo_tramo_046")
    retirada = evento(reducida, "motivo", "reserva_insuficiente")
    i = int(np.argmin(abs(t - retirada)))
    e.set_title("Retirada por presupuesto de dosis", loc="left", fontweight="bold")
    e.plot(t, previsto, color=AMBAR, label="Previsión de avance a 0,46 m/s")
    e.plot(t, 100 * columna(reducida, "utilizacion_prevista"), color=AZUL,
           label="Utilización de la decisión emitida")
    e.axhline(100., color=TINTA, linestyle="--", linewidth=.9)
    e.axvline(retirada, color=AMBAR, linestyle=":")
    e.scatter([retirada], [previsto[i]], color=AMBAR, zorder=5)
    nota = f"{previsto[i]:.1f} % a {retirada:.1f} s".replace(".", ",")
    e.annotate(nota, (retirada, previsto[i]), xytext=(49, 121),
               arrowprops={"arrowstyle": "-", "color": AMBAR}, color=AMBAR)
    e.set(xlim=(0, 85), ylim=(0, max(145., np.nanmax(previsto) + 5)), ylabel="Presupuesto [%]")
    e.legend(frameon=False, loc="upper left", fontsize=8.9)

    e = ejes[2]
    t = columna(retorno, "t_s")
    indicacion = columna(retorno, "indicacion_Sv_h")
    caducidad = evento(retorno, "estado_lectura", "vencido")
    recuperada = float(next(f["t_s"] for f in retorno if float(f["t_s"]) > caducidad
                            and f["estado_lectura"] == "operativo"))
    e.set_title("Pérdida y recuperación de lectura", loc="left", fontweight="bold")
    e.step(t, indicacion, where="post", color=AZUL, label="Indicación válida H*(10)")
    e.axvspan(caducidad, recuperada, color=AMBAR, alpha=.14, label="Lectura caducada")
    e.axvline(recuperada, color=TURQUESA, linestyle=":", label="Lectura recuperada")
    e.set(xlim=(40, 52), ylabel="Tasa [Sv/h]")
    e.relim()
    visible = (t >= 40) & (t <= 52) & np.isfinite(indicacion)
    e.set_ylim(0, max(indicacion[visible]) * 1.25)
    e.legend(loc="upper left", fontsize=8.9, ncol=3, facecolor="white", edgecolor="none", framealpha=1.)

    for e in ejes:
        e.set_xlabel("Tiempo de simulación [s]")
        e.grid(axis="y", color="#d9e4e9", linewidth=.7, zorder=0)
        formato = FuncFormatter(lambda x, _: f"{x:g}".replace(".", ","))
        e.xaxis.set_major_formatter(formato)
        e.yaxis.set_major_formatter(formato)
    fig.savefig(salida)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida", type=Path)
    args = parser.parse_args()
    dibujar(Path(__file__).resolve().parents[2] / "estudios", args.salida)
