"""Exporta las trayectorias y el cuadro de aceptación a partir de los ensayos M20."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.ticker import FuncFormatter
import numpy as np


CASOS = (
    ("obstaculo_simple", "Obstáculo simple"),
    ("obstaculos_alternos", "Obstáculos alternados"),
    ("bloqueo_total", "Bloqueo transversal"),
    ("obstaculo_presupuesto_bajo", "Presupuesto reducido"),
)


def dec(valor, digitos=2):
    return f"{valor:.{digitos}f}".replace(".", ",")


def filas(carpeta):
    with (carpeta / "registro_ros_m17.csv").open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def grafica(estudio, resultados):
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif"],
                         "font.size": 10, "axes.spines.right": False, "axes.spines.top": False})
    fig, ejes = plt.subplots(2, 2, figsize=(7.4, 4.15), sharex=True, sharey=True, constrained_layout=True)
    for eje, (caso, etiqueta) in zip(ejes.flat, CASOS, strict=True):
        eje.set_title(etiqueta, loc="left", fontweight="bold")
        eje.set_xlim(3.65, 9.35)
        eje.set_ylim(-.02, 1.52)
        eje.axhline(0., color="#516670", linewidth=.85)
        eje.axhline(1.5, color="#516670", linewidth=.85)
        eje.grid(color="#e0e8eb", linewidth=.65)
        if caso not in resultados or "geometria" not in resultados[caso]:
            eje.text(.5, .5, "Corrida sin evidencia válida", transform=eje.transAxes, ha="center")
            continue
        carpeta = estudio / caso
        cfg = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
        for caja in cfg["m20"]["obstaculos"]:
            x, y, _ = caja["min_m"]
            sx, sy, _ = caja["dimensiones_m"]
            eje.add_patch(Rectangle((y, x), sy, sx, facecolor="#eed2ad", edgecolor="#aa6230"))
        registro = filas(carpeta)
        x = np.array([float(f["x_m"]) for f in registro])
        y = np.array([float(f["y_m"]) for f in registro])
        vuelta = next((i for i, f in enumerate(registro) if f["modo"] == "retorno"), len(registro))
        eje.plot(y[:vuelta+1], x[:vuelta+1], color="#1b5894", linewidth=1.7, label="Ida")
        if vuelta < len(x):
            eje.plot(y[vuelta:], x[vuelta:], linestyle="--", color="#127160", linewidth=1.5, label="Vuelta")
            if y[vuelta] <= 9.35:
                eje.scatter(y[vuelta], x[vuelta], color="#a44c25", zorder=5, s=21, label="Inicio de retirada")
        eje.set_yticks([0, .5, 1., 1.5])
        formato = FuncFormatter(lambda n, _: f"{n:g}".replace(".", ","))
        eje.xaxis.set_major_formatter(formato)
        eje.yaxis.set_major_formatter(formato)
    for eje in ejes[:, 0]:
        eje.set_ylabel("Posición X [m]")
    for eje in ejes[1, :]:
        eje.set_xlabel("Posición Y [m]")
    manejadores, etiquetas = ejes[1, 0].get_legend_handles_labels()
    if manejadores:
        ejes[1, 0].legend(manejadores, etiquetas, frameon=True, framealpha=.95, facecolor="white",
                           edgecolor="none", fontsize=8, loc="upper right")
    fig.savefig(estudio / "trayectorias_m20.pdf")
    plt.close(fig)


def tabla(estudio, resultados):
    lineas = [
        r"\begin{table}[!htbp]", r"\centering",
        r"\caption{Resultado de la misión en lazo cerrado ante interferencias.}", r"\label{tab:m20-resultados}",
        r"\begin{tabularx}{\linewidth}{@{}p{.22\linewidth}Xrr@{}}", r"\toprule",
        r"Caso & Decisión y desenlace & Cámara [Gy(Si)] & Error [mm] \\", r"\midrule",
    ]
    motivos = {
        "inspeccion_completada": "Inspección y regreso",
        "interferencia_sin_paso": "Retirada por cierre del paso",
        "reserva_insuficiente": "Retirada por presupuesto",
        "reserva_insuficiente_inspeccion": "Retirada por presupuesto de inspección",
        "regreso_sin_paso": "Parada por cierre del regreso",
        "margen_retorno_insuficiente": "Parada por margen insuficiente de vuelta",
        "horizonte_agotado": "Interrupción al agotar el horizonte",
        "actuacion_sin_confirmacion": "Parada por falta de confirmación",
    }
    for caso, etiqueta in CASOS:
        resultado = resultados.get(caso, {})
        if "fase_final" not in resultado:
            lineas.append(rf"{etiqueta} & Corrida sin evidencia válida & -- & -- \\")
            continue
        camara = resultado["dosis_si"].get("camara")
        dosis = (f"{dec(camara['final_Gy'], 3)} / {dec(camara['presupuesto_Gy'])}" if camara else "--")
        error = dec(1000 * resultado["geometria"]["error_regreso_m"]) if resultado["fase_final"] == 8 else "--"
        accion = motivos.get(resultado["motivo_final"], "Se conserva la traza de la decisión")
        lineas.append(rf"{etiqueta} & {accion} a {dec(resultado['fin_s'], 1)}~s. & {dosis} & {error} \\")
    lineas.extend([r"\bottomrule", r"\end{tabularx}",
                   r"\notaFuente{Elaboración propia con trazas sincronizadas de ROS~2, Gazebo y Simulink. La columna de dosis indica cota final y presupuesto virtual.}",
                   r"\end{table}"])
    (estudio / "resultados_m20.tex").write_text("\n".join(lineas) + "\n", encoding="utf-8")


def dosis_y_permiso(estudio, resultados):
    fig, ejes = plt.subplots(2, 2, figsize=(7.4, 4.15), sharey=True, constrained_layout=True)
    for eje, (caso, etiqueta) in zip(ejes.flat, CASOS, strict=True):
        eje.set_title(etiqueta, loc="left", fontweight="bold")
        eje.axhline(100., color="#a44c25", linestyle=":", linewidth=1.)
        eje.set_ylim(0, 133.)
        eje.grid(axis="y", color="#e0e8eb", linewidth=.65)
        datos = resultados.get(caso, {})
        if "dosis_si" not in datos:
            eje.text(.5, .5, "Corrida sin evidencia válida", transform=eje.transAxes, ha="center")
            continue
        registro = filas(estudio / caso)
        t = np.array([float(f["t_s"]) for f in registro])
        uso = np.array([float(f["utilizacion_prevista"] or "nan") for f in registro])
        consumo = np.einsum("ji,i->ji", np.array([[float(f[f"cota_{n}_Gy"] or "nan")
                                                   for n in datos["dosis_si"]] for f in registro]),
                            [1 / d["presupuesto_Gy"] for d in datos["dosis_si"].values()])
        eje.plot(t, uso * 100, color="#16766f", label="Utilización prevista", linewidth=1.5)
        if consumo.size:
            eje.plot(t, 100 * np.max(consumo, axis=1), color="#215d9a", label="Dosis acumulada", linewidth=1.5)
        retirada = datos["inicio_retorno_s"]
        if retirada is not None:
            eje.axvline(retirada, color="#5a6067", linestyle="--", linewidth=.9, label="Inicio del regreso")
        if caso == "obstaculo_presupuesto_bajo" and retirada is not None:
            i = int(np.argmin(abs(t - retirada)))
            previsto = float(registro[i]["utilizacion_proximo_tramo_046"] or "nan") * 100
            if np.isfinite(previsto):
                eje.set_ylim(0, max(133., previsto + 9.))
                eje.scatter(retirada, previsto, color="#a44c25", s=20, zorder=5)
                eje.annotate(dec(previsto, 1) + " %", (retirada, previsto), xytext=(4, 3),
                             textcoords="offset points", color="#a44c25", fontsize=8)
        eje.set_xlim(0, t[-1] + 1.)
    for eje in ejes[:, 0]:
        eje.set_ylabel("Presupuesto [%]")
    for eje in ejes[1, :]:
        eje.set_xlabel("Tiempo de simulación [s]")
    ejes[0, 0].legend(fontsize=8, loc="upper left", frameon=False)
    fig.savefig(estudio / "dosis_m20.pdf")
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("estudio", type=Path)
    args = parser.parse_args()
    resultados = json.loads((args.estudio / "verificacion_m20.json").read_text(encoding="utf-8"))
    grafica(args.estudio, resultados)
    tabla(args.estudio, resultados)
    dosis_y_permiso(args.estudio, resultados)
