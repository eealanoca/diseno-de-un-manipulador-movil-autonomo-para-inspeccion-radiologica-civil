"""Grafica el contraste cartesiano desde los registros de validación y prueba."""

from argparse import ArgumentParser
from collections import defaultdict
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
from matplotlib.colors import LinearSegmentedColormap, LogNorm
from matplotlib.lines import Line2D
from matplotlib.ticker import FuncFormatter, MultipleLocator, NullLocator
import matplotlib.pyplot as plt
import numpy as np


REDES = {
    "dqn": ("DQN clásico", "#1D4C85", "-", "o"),
    "doble_dqn": ("Double DQN", "#9B462C", (0, (3, 2)), "D"),
}
REGLA = "Regla cartesiana"
COLOR_REGLA = "#536371"
TINTA = "#1B2531"
FONDO = "#F5F7FA"
SOBRE_Q = "#FBF1E6"
SUB_Q = "#EFF4FA"
ANCHO_FIGURA = 6.04


def formato_es(valor, _pos=None):
    return f"{valor:g}".replace(".", ",")


def leer_csv(ruta):
    with ruta.open(encoding="utf-8", newline="") as archivo:
        return list(csv.DictReader(archivo))


def configurar():
    familias = {f.name for f in font_manager.fontManager.ttflist}
    familia = next((n for n in ("Times New Roman", "TeX Gyre Termes", "Liberation Serif")
                    if n in familias), "serif")
    matplotlib.rcParams.update({
        "font.family": familia, "font.size": 11, "axes.titlesize": 11,
        "axes.labelsize": 11, "xtick.labelsize": 10, "ytick.labelsize": 10,
        "legend.fontsize": 10, "axes.spines.top": False, "axes.spines.right": False,
        "text.color": TINTA, "axes.labelcolor": TINTA, "xtick.color": TINTA, "ytick.color": TINTA,
        "axes.edgecolor": "#798793", "axes.linewidth": .65, "grid.color": "#D9E1E9",
        "grid.linewidth": .55, "xtick.major.size": 3, "ytick.major.size": 3,
        "axes.axisbelow": True, "pdf.fonttype": 42, "mathtext.fontset": "stix", "axes.unicode_minus": False,
    })


def guardar(figura, ruta):
    figura.savefig(ruta, metadata={"CreationDate": None, "ModDate": None})
    plt.close(figura)


def estilo_panel(eje):
    eje.set_facecolor(FONDO)
    eje.yaxis.set_major_formatter(FuncFormatter(formato_es))
    eje.xaxis.set_major_formatter(FuncFormatter(formato_es))
    eje.grid(axis="y")


def dibujar_curva(eje, x, media, dispersion, metodo, porcentaje=False):
    nombre, color, estilo, marca = REDES[metodo]
    inferior, superior = media - dispersion, media + dispersion
    if porcentaje:
        inferior, superior = np.clip(inferior, 0, 100), np.clip(superior, 0, 100)
    eje.fill_between(x, inferior, superior, color=color, alpha=.145, linewidth=0, zorder=2)
    abierta = marca == "o"
    eje.plot(x, media, linestyle=estilo, color=color, linewidth=1.55,
             marker=marca, markersize=4.4 if abierta else 3.25, markeredgewidth=.9,
             markerfacecolor="white" if abierta else color, label=nombre,
             clip_on=False, zorder=4 if abierta else 5)


def porcentaje_eje(eje):
    eje.set(ylim=(0, 106), yticks=(0, 25, 50, 75, 100))


def leyenda_curvas(figura, eje, y, con_regla=False):
    trazos, nombres = eje.get_legend_handles_labels()
    etiquetas = [r[0] for r in REDES.values()] + ([REGLA] if con_regla else [])
    por_etiqueta = dict(zip(nombres, trazos, strict=True))
    figura.legend([por_etiqueta[n] for n in etiquetas], etiquetas, loc="upper center",
                  bbox_to_anchor=(.5, y), frameon=False, ncol=len(etiquetas),
                  handlelength=2.25, columnspacing=1.4)


def curvas(ruta, destino):
    filas = leer_csv(ruta / "validacion_por_condicion.csv")
    with (ruta / "protocolo_entrenamiento.json").open(encoding="utf-8") as archivo:
        protocolo = json.load(archivo)
    n_semillas = len(protocolo["semillas_entrenamiento"])
    cortes = np.array(protocolo["pasos_instantaneas"])
    figura, ejes = plt.subplots(2, 2, figsize=(ANCHO_FIGURA, 4.32), sharex=True)
    figura.subplots_adjust(left=.105, right=.983, bottom=.14, top=.775, wspace=.365, hspace=.60)
    paneles = (
        ("total", "fraccion_exito", "(a) Éxito global", "Éxito [%]"),
        ("total", "retorno_medio", "(b) Retorno medio", "Retorno por episodio"),
        ("sin_interferencia", "fraccion_exito", "(c) Éxito sin obstáculo", "Éxito [%]"),
        ("con_interferencia", "fraccion_exito", "(d) Éxito con obstáculo", "Éxito [%]"),
    )
    for eje, (condicion, metrica, titulo, etiqueta_y) in zip(ejes.flat, paneles):
        grupo = [f for f in filas if f["condicion"] == condicion]
        referencia, = [f for f in grupo if f["metodo"] == "regla_cartesiana"]
        es_exito = metrica == "fraccion_exito"
        escala = 100 if es_exito else 1
        valor_regla = float(referencia[metrica]) * escala
        medias = {}
        estilo_panel(eje)
        eje.axhline(valor_regla, color=COLOR_REGLA, linestyle=(0, (1, 2)),
                    linewidth=1.35, label=REGLA, zorder=3)
        for metodo in REDES:
            por_corte = defaultdict(list)
            for fila in grupo:
                if fila["metodo"] == metodo:
                    por_corte[int(fila["pasos_ambientales"])].append(float(fila[metrica]) * escala)
            if any(len(por_corte[k]) != n_semillas for k in cortes):
                raise ValueError(f"Falta una semilla para {metodo} en {condicion}.")
            datos = np.array([por_corte[k] for k in cortes])
            media = datos.mean(axis=1)
            dispersion = datos.std(axis=1, ddof=1) if n_semillas > 1 else np.zeros(len(cortes))
            dibujar_curva(eje, cortes / 1000, media, dispersion, metodo, porcentaje=es_exito)
            medias[metodo] = media
        eje.text(0, 1.17, titulo, transform=eje.transAxes, fontweight="bold")
        eje.text(1, 1.17, f"{referencia['episodios']} casos", transform=eje.transAxes, ha="right",
                 fontsize=10, color=COLOR_REGLA)
        coincide = all(np.allclose(m, valor_regla) for m in medias.values())
        if coincide:
            valor = formato_es(valor_regla) + (" %" if es_exito else "")
            eje.text(.5, .48, f"{valor} en los tres métodos", transform=eje.transAxes, ha="center",
                     fontsize=10, color=COLOR_REGLA,
                     bbox=dict(facecolor=FONDO, edgecolor="none", pad=2))
        else:
            for x, metodo in zip((0., .46), REDES):
                color = REDES[metodo][1]
                precision = 1 if es_exito else 2
                valor = f"{medias[metodo][-1]:.{precision}f}".replace(".", ",") + (" %" if es_exito else "")
                nombre = "DQN" if metodo == "dqn" else "Double"
                eje.text(x, 1.045, f"{nombre} {valor}", transform=eje.transAxes, color=color,
                         fontsize=10)
        eje.set_ylabel(etiqueta_y)
        if es_exito:
            porcentaje_eje(eje)
        else:
            eje.yaxis.set_major_locator(MultipleLocator(10))
    for eje in ejes[-1]:
        eje.set_xticks(cortes / 1000)
    figura.supxlabel("Interacciones de entrenamiento [miles]", y=.032)
    leyenda_curvas(figura, ejes[0, 0], .992, con_regla=True)
    figura.text(.5, .902, f"Media ± DE entre {n_semillas} semillas · Valores del último corte",
                ha="center", va="center", fontsize=10, color=COLOR_REGLA)
    guardar(figura, destino)


def calibracion(ruta, destino):
    with (ruta / "comparacion_politicas.json").open(encoding="utf-8") as archivo:
        resumen = json.load(archivo)
    filas = leer_csv(ruta / "comparacion_decisiones.csv")
    conjuntos = {}
    for metodo in REDES:
        semilla = str(resumen["redes_elegidas_validacion"][metodo])
        conjuntos[metodo] = np.array([
            (float(f["retorno_descontado_restante"]), float(f["q_elegido"]))
            for f in filas if f["metodo"] == metodo and f["semilla_red"] == semilla
        ])
    valores = np.concatenate(tuple(conjuntos.values()))
    inferior = 5 * np.floor(valores.min() / 5)
    superior = 5 * np.ceil(valores.max() / 5)
    # El mismo rango, retícula y escala de color permiten comparar las dos distribuciones.
    extension = (inferior, superior, inferior, superior)
    figura, ejes = plt.subplots(1, 2, figsize=(ANCHO_FIGURA, 3.24), sharex=True, sharey=True)
    figura.subplots_adjust(left=.105, right=.981, bottom=.31, top=.829, wspace=.13)
    paleta = LinearSegmentedColormap.from_list("densidad", ["#B0D3CE", "#58A093", "#23736F", "#083F48"])
    diagonal = Line2D([], [], color=COLOR_REGLA, linestyle=(0, (4, 2)), linewidth=1.10)
    densidades = []
    for i, (eje, (metodo, (nombre, color, _, _))) in enumerate(zip(ejes, REDES.items(), strict=True)):
        g, q = conjuntos[metodo].T
        eje.set_facecolor(SUB_Q)
        eje.fill_between((inferior, superior), (inferior, superior), superior,
                         color=SOBRE_Q, linewidth=0, zorder=0)
        densidades.append(eje.hexbin(g, q, extent=extension, gridsize=29, mincnt=1,
                                     cmap=paleta, linewidths=.16, edgecolors="face", zorder=2))
        eje.plot((inferior, superior), (inferior, superior), color=diagonal.get_color(),
                 linewidth=diagonal.get_linewidth(), linestyle=(0, (4, 2)), zorder=3)
        eje.set(xlim=(inferior, superior), ylim=(inferior, superior), aspect="equal")
        cantidad = f"{len(g):,}".replace(",", r"\,")
        eje.text(0, 1.20, f"({chr(97 + i)}) {nombre}", transform=eje.transAxes,
                 fontweight="bold", color=color)
        eje.text(1, 1.20, rf"$n={cantidad}$", transform=eje.transAxes, ha="right", fontsize=10)
        error = resumen["resumen_por_metodo"][metodo]["total"]["error_q"]
        sesgo, mae = (f"{error[clave]:.2f}".replace(".", ",").replace("-", "−")
                      for clave in ("sesgo", "mae"))
        eje.text(0, 1.055, f"Sesgo {sesgo}  ·  MAE {mae}", transform=eje.transAxes,
                 fontsize=10, color=COLOR_REGLA)
        eje.xaxis.set_major_locator(MultipleLocator(5))
        eje.yaxis.set_major_locator(MultipleLocator(5))
        eje.grid()
        eje.text(.055, .90, "Sobreestimación", transform=eje.transAxes,
                 fontsize=9, color="#865332")
        eje.text(.945, .075, "Subestimación", transform=eje.transAxes, ha="right",
                 fontsize=9, color=REDES["dqn"][1])
    norma = LogNorm(vmin=1, vmax=max(float(h.get_array().max()) for h in densidades))
    for densidad in densidades:
        densidad.set_norm(norma)
    marcas = [k for k in (1, 10, 100, 1000) if 1.6 * k <= norma.vmax]
    marcas = marcas + [int(norma.vmax)] if marcas else [int(norma.vmax)]
    barra = figura.colorbar(densidades[0], cax=figura.add_axes((.245, .085, .30, .028)),
                            orientation="horizontal", ticks=marcas,
                            format=FuncFormatter(formato_es))
    barra.ax.xaxis.set_minor_locator(NullLocator())
    barra.ax.tick_params(labelsize=9, pad=2)
    barra.outline.set_visible(False)
    figura.text(.225, .1, "Decisiones por celda", fontsize=10, ha="right", va="center")
    ejes[0].set_ylabel(r"Valor de la acción $Q_\theta(s_t,a_t)$")
    figura.supxlabel(r"Retorno descontado observado $G_t$", x=.529, y=.160)
    figura.legend([diagonal], [r"Igualdad $Q=G_t$"], frameon=False,
                  loc="center left", bbox_to_anchor=(.63, .103), borderaxespad=0)
    guardar(figura, destino)


def historia_ajuste(ruta, destino):
    filas = leer_csv(ruta / "entrenamiento.csv")
    ancho = 5000
    ventanas = defaultdict(list)
    ajustes_anteriores = defaultdict(int)
    for fila in filas:
        metodo, semilla = fila["metodo"], int(fila["semilla_red"])
        pasos = int(fila["pasos_ambientales"])
        ajustes = int(fila["actualizaciones"])
        nuevos = ajustes - ajustes_anteriores[metodo, semilla]
        ajustes_anteriores[metodo, semilla] = ajustes
        perdida = float(fila["perdida_huber"]) if nuevos else 0.
        ventana = (pasos - 1) // ancho
        ventanas[metodo, ventana, semilla].append((fila["exito"] == "True", perdida, nuevos))

    figura, ejes = plt.subplots(1, 2, figsize=(ANCHO_FIGURA, 2.48))
    figura.subplots_adjust(left=.105, right=.983, bottom=.25, top=.75, wspace=.365)
    for metodo in REDES:
        resumenes = defaultdict(list)
        for (m, ventana, _), datos in ventanas.items():
            if m != metodo:
                continue
            exito, perdida, ajustes = np.array(datos).T
            promedio = np.average(perdida, weights=ajustes) if ajustes.sum() else np.nan
            resumenes[ventana].append((100 * exito.mean(), promedio))
        cortes = sorted(resumenes)
        x = (np.asarray(cortes) + .5) * ancho / 1000
        for i, eje in enumerate(ejes):
            series = [np.asarray(resumenes[k])[:, i] for k in cortes]
            media = np.array([np.nanmean(v) for v in series])
            dispersion = np.array([np.nanstd(v, ddof=1) for v in series])
            dibujar_curva(eje, x, media, dispersion, metodo, porcentaje=i == 0)
    fin = (max(k[1] for k in ventanas) + 1) * ancho / 1000
    for eje, titulo, unidad in zip(ejes, ("(a) Episodios de ajuste", "(b) Pérdida de ajuste"),
                                   ("Éxito [%]", "Pérdida de Huber")):
        estilo_panel(eje)
        eje.set_title(titulo, loc="left", fontweight="bold", pad=6)
        eje.set_ylabel(unidad)
        eje.set(xlim=(0, fin))
        eje.xaxis.set_major_locator(MultipleLocator(10))
    porcentaje_eje(ejes[0])
    ejes[1].yaxis.set_major_locator(MultipleLocator(.025))
    figura.supxlabel("Interacciones de entrenamiento [miles]", y=.035)
    leyenda_curvas(figura, ejes[0], .993)
    guardar(figura, destino)


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("registros", type=Path)
    cli.add_argument("figuras", type=Path)
    argumentos = cli.parse_args()
    argumentos.figuras.mkdir(parents=True, exist_ok=True)
    configurar()
    curvas(argumentos.registros, argumentos.figuras / "dqn_curvas_comparadas.pdf")
    calibracion(argumentos.registros, argumentos.figuras / "dqn_calibracion_q.pdf")
    historia_ajuste(argumentos.registros, argumentos.figuras / "dqn_historial_ajuste.pdf")


if __name__ == "__main__":
    main()
