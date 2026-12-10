"""Genera figuras vectoriales y tablas desde las trazas del control integrado."""

from argparse import ArgumentParser
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import fontManager
from matplotlib.ticker import FuncFormatter
import numpy as np

from verificar import columnas, leer_csv, leer_json, leer_jsonl, seis


AZUL = "#234F79"
TURQUESA = "#236960"
MARRON = "#9A452A"
GRIS = "#4A5662"
FONDO = "#F3F6F8"
FOCO = "#E0EEE9"


def numero(x, decimales=2):
    return f"{x:.{decimales}f}".replace(".", ",").replace("-", "−")


def configurar():
    disponibles = {f.name for f in fontManager.ttflist}
    fuente = "Times New Roman" if "Times New Roman" in disponibles else "Liberation Serif"
    plt.rcParams.update({"font.family": fuente, "font.size": 10.5, "axes.spines.top": False,
                         "axes.spines.right": False, "axes.axisbelow": True,
                         "axes.edgecolor": "#71808C", "pdf.fonttype": 42,
                         "mathtext.fontset": "stix", "grid.color": "#D8E0E4",
                         "grid.linewidth": .55, "axes.labelcolor": "#24313C"})


def panel(eje, tit, ylabel):
    eje.set_title(tit, loc="left", fontweight="bold", fontsize=10.5, pad=5)
    eje.set_ylabel(ylabel)
    eje.set_facecolor(FONDO)
    eje.grid(axis="y")
    eje.xaxis.set_major_formatter(FuncFormatter(lambda n, _: f"{n:g}".replace(".", ",")))
    eje.yaxis.set_major_formatter(FuncFormatter(lambda n, _: f"{n:g}".replace(".", ",")))


def guardar(figura, archivo):
    figura.savefig(archivo, metadata={"CreationDate": None, "ModDate": None})
    plt.close(figura)


def pintar_mision(caso, resultados, archivo):
    registros = leer_csv(caso / "registro_ros_m17.csv")
    tiempo, x, y, v, w, vm, wm, gamma, reserva = columnas(
        registros, ["t_s", "x_m", "y_m", "v_m_s", "w_rad_s", "v_medida_m_s", "w_medida_rad_s",
                    "cota_camara_Gy", "retorno_camara_Gy"]).T
    inicio, fin = (resultados[k] for k in ("inicio_brazo_s", "fin_brazo_s"))
    figura = plt.figure(figsize=(6.05, 3.75))
    grilla = figura.add_gridspec(3, 2, left=.11, right=.982, top=.927, bottom=.245,
                                wspace=.48, hspace=.24, width_ratios=(.88, 1.4))
    ruta = figura.add_subplot(grilla[:, 0])
    eje_v = figura.add_subplot(grilla[0, 1])
    eje_w = figura.add_subplot(grilla[1, 1], sharex=eje_v)
    dosis = figura.add_subplot(grilla[2, 1], sharex=eje_v)
    panel(ruta, "(a) Trayectoria de la base", "Posición Y [m]")
    ruta.set_xlabel("Posición X [m]")
    ruta.grid(axis="both")
    for mascara, color, estilo, leyenda in (
            (tiempo <= inicio, AZUL, "-", "Aproximación"),
            (tiempo >= fin, TURQUESA, "--", "Regreso")):
        ruta.plot(x[mascara], y[mascara], linestyle=estilo, color=color, lw=1.5, label=leyenda)
    i = int(np.argmin(np.abs(tiempo - inicio)))
    ruta.scatter([x[0], x[-1]], [y[0], y[-1]], s=18, facecolors="white", edgecolors=GRIS,
                 linewidths=.85, zorder=3)
    ruta.scatter(x[i], y[i], color=MARRON, marker="D", s=24, label="Estación", zorder=4)
    ruta.set_aspect("equal", adjustable="datalim")
    leyenda_ruta = ["Aproximación", "Regreso", "Estación"]
    manejadores, _ = ruta.get_legend_handles_labels()
    ruta.legend(manejadores, leyenda_ruta, loc="upper center", bbox_to_anchor=(.46, -.19),
                ncol=1, frameon=False, fontsize=8.0, borderaxespad=0, labelspacing=.24)
    for eje, titulo, unidad in ((eje_v, "(b) Consignas y reserva", r"$v$ [m/s]"),
                               (eje_w, "", r"$\omega$ [rad/s]"), (dosis, "", "Dosis [Gy(Si)]")):
        panel(eje, titulo, unidad)
        eje.axvspan(inicio, fin, color=FOCO, zorder=0, lw=0)
        eje.set_xlim(0, tiempo[-1])
    eje_v.step(tiempo, v, where="post", color=AZUL, lw=1)
    eje_w.step(tiempo, w, where="post", color=AZUL, lw=1)
    eje_v.plot(tiempo, vm, color="#718492", ls=":", lw=.65)
    eje_w.plot(tiempo, wm, color="#718492", ls=":", lw=.65)
    eje_v.text((inicio + fin)/2, eje_v.get_ylim()[1]*.86, "Brazo activo",
               ha="center", fontsize=8, color=TURQUESA)
    dosis.plot(tiempo, gamma, color=MARRON, lw=1.4, label="Acumulada")
    dosis.plot(tiempo, gamma + reserva, ls="--", color=GRIS, lw=1.1, label="Con reserva")
    if resultados["modo_recorrido"] == "completo":
        dosis.axhline(resultados["presupuesto_camara_Gy"], color=MARRON, ls=":", lw=.8, label="Presupuesto")
    for eje in (eje_v, eje_w):
        eje.tick_params(labelbottom=False)
    dosis.set_xlabel("Tiempo de misión [s]")
    dosis.legend(loc="upper center", bbox_to_anchor=(.48, -.63), frameon=False,
                 ncol=3, fontsize=8, columnspacing=.8, handlelength=1.6)
    guardar(figura, archivo)


def pintar_brazo(caso, resultados, archivo):
    brazo = caso / "brazo_en_linea"
    registros = leer_csv(brazo / "trafico_brazo.csv")
    decisiones = leer_jsonl(brazo / "decisiones_en_linea.jsonl")
    tiempo = columnas(registros, ["t_s"])[:, 0]
    q = seis(registros, "q{}_rad")
    ref = seis(registros, "q_activa{}_rad")
    pares = seis(registros, "tau{}_Nm")
    escena = leer_json(brazo / "escena.json")
    q_est = np.array(escena["estiba_rad"])
    toma, deposito = resultados["tiempos_pinza_s"]

    figura, ejes = plt.subplots(3, 1, sharex=True, figsize=(6.05, 3.84))
    figura.subplots_adjust(left=.123, right=.97, top=.89, bottom=.135, hspace=.56)
    colores = [AZUL, MARRON, TURQUESA]
    for eje, titulo, unidad in (
        (ejes[0], "(a) Posición articular relativa a estiba", "[rad]"),
        (ejes[1], "(b) Error de seguimiento", "[mrad]"),
        (ejes[2], "(c) Par aplicado e inferencias", "[N m]"),
    ):
        panel(eje, titulo, unidad)
        eje.axvspan(toma, deposito, color=FOCO, zorder=0, lw=0)
        eje.set_xlim(0, tiempo[-1])
    for j, color in enumerate(colores):
        ejes[0].plot(tiempo, q[:, j] - q_est[j], color=color, lw=1.4, label=f"J{j+1}")
        ejes[0].plot(tiempo, ref[:, j] - q_est[j], color=color, ls=":", lw=.85)
        ejes[2].plot(tiempo, pares[:, j], color=color, lw=1.1)
    ejes[1].plot(tiempo, 1000*np.max(np.abs(q - ref), axis=1), color=GRIS, lw=.95)
    inferior, superior = ejes[2].get_ylim()
    ejes[2].vlines([r["t_s"] for r in decisiones], inferior + (superior-inferior)*.05,
                  inferior + (superior-inferior)*.13, color=TURQUESA, lw=.7)
    ejes[-1].set_xlabel("Tiempo desde la autorización del brazo [s]")
    manejadores, etiquetas = ejes[0].get_legend_handles_labels()
    figura.legend(manejadores, etiquetas, loc="upper center", bbox_to_anchor=(.39, 1.),
                  frameon=False, ncol=3, fontsize=9)
    figura.text(.60, .949, "Sombreado: pinza cerrada", color=TURQUESA, fontsize=8.5)
    guardar(figura, archivo)


def guardar_datos(resultados, destino):
    filas = []
    campos = [
        ("Tiempo de misión [s]", "duracion_total_s", 1, 2),
        ("Inicio / fin de brazo [s]", None, 1, 2),
        ("Consignas base", "ciclos_base", 1, 0),
        ("Ciclos de espera / desvío", "cruce", 1, 0),
        ("Consignas nulas durante maniobra", "ciclos_orugas_nulas", 1, 0),
        ("Muestras a 20 ms", "muestras_articulares", 1, 0),
        ("Inferencias Double DQN", "confirmaciones_drl", 1, 0),
        ("Error final de estiba [mrad]", "estiba_error_max_rad", 1000, 3),
        ("Error final de regreso [mm]", "error_retorno_m", 1000, 2),
        ("Cota final de cámara [Gy(Si)]", "cota_camara_final_Gy", 1, 3),
    ]
    for nombre, campo, escala, decimales in campos:
        pares = {None: ("inicio_brazo_s", "fin_brazo_s"),
                 "cruce": ("ciclos_espera_cruce", "ciclos_desvio_cruce")}
        valores = [" / ".join(numero(r[k], decimales) for k in pares[campo])
                   if campo in pares else numero(r[campo]*escala, decimales) for r in resultados]
        if len(valores) == 1:
            valores.append("--")
        filas.append(" & ".join([nombre, *valores]) + r" \\")
    escribir_filas(destino, "filasControlIntegradoCasos", filas)


def escribir_filas(destino, macro, filas):
    destino.write_text(f"\\def\\{macro}{{%\n" + "\n".join(filas) + "\n}\n", encoding="utf-8")


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("destino", type=Path)
    cli.add_argument("casos", type=Path, nargs="+", help="Ensayo de estación y, si existe, ruta completa.")
    args = cli.parse_args()
    if len(args.casos) > 2:
        cli.error("Indique como máximo el ensayo de estación y la ruta completa.")
    destino = args.destino
    destino.mkdir(parents=True, exist_ok=True)
    configurar()
    resultados = [leer_json(caso / "metricas_control_integrado.json") for caso in args.casos]
    guardar_datos(resultados, destino / "control_integrado_casos.tex")
    caso, datos = args.casos[-1], resultados[-1]
    pintar_mision(caso, datos, destino / "control_integrado_mision.pdf")
    pintar_brazo(caso, datos, destino / "control_integrado_brazo.pdf")
    filas = []
    for j, valores in enumerate(zip(datos["error_articular_rms_rad"], datos["error_articular_max_rad"],
                                    datos["pares_pico_Nm"], strict=True), start=1):
        valores = [numero(v*escala, 3) for v, escala in zip(valores, (1000, 1000, 1), strict=True)]
        filas.append(" & ".join([f"J{j}", *valores]) + r" \\")
    escribir_filas(destino / "control_integrado_juntas.tex", "filasControlIntegradoJuntas", filas)


if __name__ == "__main__":
    main()
