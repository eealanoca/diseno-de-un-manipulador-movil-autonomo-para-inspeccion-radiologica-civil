"""Genera las gráficas de los fallos M18 y el cuadro del capítulo III."""

import argparse
from csv import DictReader
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter, MultipleLocator
import numpy as np

CASOS = ("saturacion", "recuperacion")
AZUL = "#225d80"
ROJO = "#b34f29"
VERDE = "#27816e"
GRIS = "#425362"


def numero(x, dec=2):
    return format(x, f".{dec}f").replace(".", ",")


def datos(carpeta):
    with (carpeta/"registro_ros_m17.csv").open(newline="", encoding="utf-8") as csv:
        filas = list(DictReader(csv))

    def serie(clave):
        return np.array([float(fila[clave] or "nan") for fila in filas])

    return {clave: serie(clave) for clave in (
        "t_s", "v_m_s", "v_medida_m_s", "w_rad_s", "t_lectura_s", "lectura_valida",
        "indicacion_Sv_h", "ultima_indicacion_Sv_h", "fase",
    )}


def graficar(raiz, resumen):
    plt.rcParams.update({
        "font.family": "Times New Roman", "font.size": 11, "pdf.fonttype": 42,
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.titleweight": "bold", "axes.titlecolor": "#203342",
    })
    fig, axs = plt.subplots(2, 2, figsize=(8.15, 5.1), layout="constrained",
                            sharex="col", gridspec_kw={"height_ratios": (1., .87)})
    for columna, caso in enumerate(CASOS):
        r = resumen[caso]
        lectura, movimiento = axs[:,columna]
        d = datos(raiz/caso)
        t = d["t_s"]
        corta = r["inyeccion_s"]
        detecta = r["deteccion_s"]
        inicia = r["inicio_retirada_s"]
        reanuda = r["recuperacion_lectura_s"]
        valido = d["lectura_valida"] == 1
        nuevos = np.r_[True, np.diff(d["t_lectura_s"]) > 1.e-8]
        lectura.set_title(
            "a) Saturación sostenida" if caso=="saturacion" else "b) Señal interrumpida y recuperada",
            loc="left", pad=8,
        )
        lectura.axhline(1000., color=GRIS, linestyle=":", linewidth=.8)
        lectura.text(48.9, 984., "Techo de rango", color=GRIS, ha="right", va="top")
        retenida = (t >= corta) & (t < reanuda) if reanuda is not None else np.zeros(len(t), dtype=bool)
        lectura.step(t, np.where(valido & ~retenida,d["indicacion_Sv_h"],np.nan), where="post",
                     color=AZUL, linewidth=1.55)
        lectura.step(t, np.where(valido & retenida,d["indicacion_Sv_h"],np.nan), where="post",
                     color=GRIS, linewidth=1.05, linestyle="--")
        lectura.scatter(t[valido & nuevos], d["indicacion_Sv_h"][valido & nuevos],
                        c=AZUL,s=10,zorder=3)

        if caso == "saturacion":
            tope = nuevos & ~valido & np.isfinite(d["ultima_indicacion_Sv_h"])
            lectura.scatter(t[tope], d["ultima_indicacion_Sv_h"][tope],
                            c=ROJO,s=19,marker="x",zorder=4)
            lectura.annotate("1000 Sv/h, inválida", (detecta, 1000.),
                             xytext=(45.62, 774.), color=ROJO, ha="left",
                             arrowprops={"arrowstyle":"-", "color":ROJO, "lw":.75})
        else:
            lectura.axvspan(corta, reanuda, facecolor="#e6c399", edgecolor="none", alpha=.28)
            lectura.text((corta+reanuda)/2,245,"Sin publicaciones nuevas",ha="center",color="#6a4628")
            lectura.axvline(reanuda,c=VERDE,linestyle="--",linewidth=.9)
            confirma = int(np.searchsorted(t, reanuda-1e-8))
            lectura.annotate("Lectura recuperada",(reanuda,d["indicacion_Sv_h"][confirma]),
                             xytext=(48.9,720),ha="right",color=VERDE,
                             arrowprops={"arrowstyle":"-", "color":VERDE, "lw":.75})
        lectura.set_ylim(0.,1130.)

        for panel in (lectura, movimiento):
            panel.axvline(detecta,color=ROJO,linewidth=1.0,linestyle="--",alpha=.8)
            panel.grid(alpha=.26,color="#9aacb4")
            panel.set_axisbelow(True)
        movimiento.axvspan(inicia,49.1,facecolor=VERDE,edgecolor="none",alpha=.11)
        movimiento.step(t,d["v_m_s"],where="post",color=ROJO,linewidth=1.45,label="Consigna")
        movimiento.plot(t,d["v_medida_m_s"],color=GRIS,linewidth=1.1,label="Planta")
        giro = abs(d["w_rad_s"][int(np.searchsorted(t,inicia-1e-8))])
        movimiento.text(48.95,.29,"Retirada enclavada",color=VERDE,ha="right",va="top")
        movimiento.text(48.95,.235,f"Giro inicial: {numero(giro)} rad/s",
                        color=VERDE,ha="right",va="top",fontsize=10)
        movimiento.text(detecta-.11,.055,f"{numero(detecta,1)} s",color=ROJO,ha="right")
        if reanuda is not None:
            movimiento.axvline(reanuda,c=VERDE,linestyle="--",linewidth=.9)
        movimiento.set(xlim=(42.7,49.1),ylim=(-.065,.45),xlabel="Tiempo de Gazebo [s]")
        movimiento.xaxis.set_major_locator(MultipleLocator(1))
        for panel in (lectura, movimiento):
            panel.yaxis.set_major_formatter(FuncFormatter(lambda valor,_: f"{valor:g}".replace(".",",")))
    axs[0,0].set_ylabel("Tasa de H*(10) [Sv/h]")
    axs[1,0].set_ylabel("Velocidad [m/s]")
    axs[1,0].legend(loc="upper left",frameon=False,fontsize=9.6,ncol=2)
    fig.savefig(raiz/"fallos_dosimetro.pdf")
    plt.close(fig)


def escribir(ruta, resumen):
    s, r = (resumen[c] for c in CASOS)
    filas = []
    for nombre, caso in zip(("Saturación", "Pérdida y recuperación"),(s,r),strict=True):
        filas.append(
            f"{nombre} & {numero(caso['deteccion_s'],1)} & {numero(caso['inicio_retirada_s'],1)} & "
            f"{numero(caso['fin_s'],1)} & {numero(caso['retorno_mm'])} " + r"\\"
        )
    texto = r"""
\begin{table}[H]
\centering
\caption{Detección y retirada en M18 con 2 kg en estiba.}
\label{tab:m18-fallos}
\begin{tabular}{@{}lrrrr@{}}
\toprule
Ensayo & Detección [s] & Retirada [s] & Llegada [s] & Error [mm] \\
\midrule
""" + "\n".join(filas) + r"""
\bottomrule
\end{tabular}
\end{table}
"""
    texto += (
        f"Desde la inyección a {numero(s['inyeccion_s'],1)} s, la plataforma avanzó "
        f"{numero(100*s['avance_hasta_deteccion_m'],1)} cm hasta detectar saturación "
        f"y {numero(100*r['avance_hasta_deteccion_m'],1)} cm hasta detectar caducidad. "
        f"El supervisor procesó la primera lectura recuperada a los {numero(r['recuperacion_lectura_s'],1)} s. "
        "La inspección permaneció inhibida durante el regreso. "
        f"Las cotas finales de cámara fueron {numero(s['dosis_por_equipo_Gy']['camara'],3)} "
        f"y {numero(r['dosis_por_equipo_Gy']['camara'],3)} Gy(Si).\n"
    )
    ruta.write_text(texto, encoding="utf-8")


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("estudio",type=Path)
    p.add_argument("latex",type=Path)
    args = p.parse_args()
    resumen = json.loads((args.estudio/"verificacion_ros_m18.json").read_text())
    graficar(args.estudio,resumen)
    escribir(args.latex/"js6300_m18_resultados.tex",resumen)
