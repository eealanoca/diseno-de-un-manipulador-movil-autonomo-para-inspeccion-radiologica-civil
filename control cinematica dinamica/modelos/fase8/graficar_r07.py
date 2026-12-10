"""Figuras y tablas del capítulo III a partir de las salidas del modelo eléctrico."""

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import FuncFormatter

from evaluar_r07 import ESTUDIO, JUNTAS, MODELO, leer_csv, leer_json


def numero(valor, decimales=2):
    return f"{valor:.{decimales}f}".replace(".", ",")


def escribir_filas(ruta, filas):
    separador = r" \\" + "\n"
    ruta.write_text(separador.join(" & ".join(fila) for fila in filas) + "\n", encoding="utf-8")


def generar(estudio):
    datos = leer_json(estudio / "resumen_electromecanico.json")
    traza = leer_csv(estudio / "balance_nominal.csv")
    plt.rcParams.update({"font.family": "Times New Roman", "font.size": 11, "axes.spines.top": False,
                         "axes.spines.right": False, "figure.dpi": 220})
    etiqueta_decimal = FuncFormatter(lambda valor, _: f"{valor:g}".replace(".", ","))
    fig, (p, c) = plt.subplots(2, 1, figsize=(7.1, 4.6), layout="constrained")
    t = traza["t_s"]
    p.plot(t, traza["bus_W"], label="Demanda total", color="#143952", lw=1.8)
    p.plot(t, sum(traza[f"entrada_{j}_W"] for j in JUNTAS), label="Seis accionamientos", color="#a24b22")
    p.plot(t, traza["frenos_W"], label="Frenos del brazo", color="#376e5b", ls="--")
    p.set(xlabel="Tiempo (s)", ylabel="Potencia (W)")
    p.legend(ncol=3, loc="upper right", frameon=False)
    p.set_ylim(0, 107)
    p.xaxis.set_major_formatter(etiqueta_decimal)
    for k, leyenda, color in (("pd", "PD", "#143952"), ("pd_ff", "PD con par anticipado", "#a24b22"),
                              ("pd_ff_inercia", "Par anticipado e inercia +25 %", "#376e5b")):
        errores = datos["casos"]["nominal"]["control_diagonal"][k]["rms_deg"]
        c.plot(JUNTAS, errores, marker="o", color=color, label=leyenda, lw=1.4, ms=4)
    c.set_yscale("symlog", linthresh=0.0001)
    c.set(ylabel="Error RMS (°)")
    c.legend(loc="upper right", bbox_to_anchor=(1, 1.06), ncol=2, frameon=False, fontsize=9)
    for eje in (p, c):
        eje.grid(axis="y", alpha=0.28)
    c.set_ylim(-0.000016, 120)
    fig.savefig(estudio / "potencia_y_control_r07.png")
    plt.close(fig)

    nombres = {"nominal": "Nominal", "par_externo_j2": "Par externo en J2", "orientacion": "Orientación"}
    filas = [(nombres[k], numero(v["duracion_s"]), numero(v["pico_bus_W"], 1),
              numero(v["energia_bus_Wh"], 3)) for k, v in datos["casos"].items()]
    escribir_filas(estudio / "casos_electromecanicos_r07.tex", filas)
    campos_bobina = ("I_frio_A", "I_caliente_A", "I_min_A", "W_mantenimiento")
    filas = [(j, *(numero(f[k], 2) for k in campos_bobina)) for j, f in datos["frenos"].items()]
    escribir_filas(estudio / "bobinas_r07.tex", filas)
    macro = []
    for k, v in {**datos["dimensionamiento"], **datos["envolventes_W"]}.items():
        nombre = "".join(letra for letra in k.title() if letra.isalpha())
        macro.append(r"\newcommand{\el" + nombre + "}{" + numero(v) + "}")
    (estudio / "magnitudes_r07.tex").write_text("\n".join(macro) + "\n", encoding="utf-8")

    if (estudio / "verificacion_simscape.json").is_file():
        graficar_simscape(estudio, datos, etiqueta_decimal)


def graficar_simscape(estudio, datos, etiqueta_decimal):
    precarga = leer_csv(estudio / "precarga_simscape.csv")
    bobina = leer_csv(estudio / "bobina_simscape.csv")
    resultado = leer_json(estudio / "verificacion_simscape.json")
    parametros = leer_json(MODELO / "parametros_r07.json")
    t_ms = 1e3 * (bobina["tiempo_s"] - parametros["ensayo_bobina"]["corte_s"])
    seleccion = (t_ms >= -8) & (t_ms <= 20)
    fig, (v, i) = plt.subplots(1, 2, figsize=(7.1, 2.7), layout="constrained")
    v.plot(precarga["tiempo_s"], precarga["bus_V"], color="#143952", label="Simscape")
    v.plot(precarga["tiempo_s"], precarga["referencia_V"], ls="--", color="#a24b22", label="Solución RC")
    v.axvline(resultado["precarga_t95_s"], color="#376e5b", ls=":", label="95 %")
    v.set(xlabel="Tiempo (s)", ylabel="Tensión de bus (V)")
    i.plot(t_ms[seleccion], bobina["bobina_J2_A"][seleccion], color="#143952", label="Simscape")
    i.plot(t_ms[seleccion], bobina["referencia_A"][seleccion], ls="--", color="#a24b22", label="Solución RL")
    i.axhline(datos["frenos"]["J2"]["I_min_A"], color="#376e5b", ls=":", label="Umbral de liberación")
    i.set(xlabel="Tiempo respecto al corte (ms)", ylabel="Corriente J2 (A)")
    for eje in (v, i):
        eje.xaxis.set_major_formatter(etiqueta_decimal)
        eje.yaxis.set_major_formatter(etiqueta_decimal)
        eje.grid(axis="y", alpha=0.28)
    v.legend(loc="lower right", frameon=False, fontsize=9)
    i.legend(loc="upper right", frameon=True, edgecolor="none", fontsize=9)
    fig.savefig(estudio / "alimentacion_simscape_r07.png")
    plt.close(fig)


if __name__ == "__main__":
    generar(ESTUDIO)
