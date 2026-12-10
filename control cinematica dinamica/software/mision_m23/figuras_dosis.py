"""Coteja la dosimetría de la misión y dibuja las magnitudes con sus unidades."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LogNorm
from matplotlib import patheffects
from matplotlib.ticker import FuncFormatter, LogFormatterMathtext
import numpy as np


TOL = 1.e-8
ALTURA_CAMPO_M = 0.80
ETIQUETAS = {"cruce_cercano": "Cruce cercano", "cruce_anticipado": "Cruce anticipado",
             "presupuesto_reducido": "Presupuesto reducido"}
AZUL = "#24578a"
VERDE = "#16736b"
NARANJA = "#ab5525"
GRIS = "#66717b"
REJILLA = "#dce5ec"
ROJO = "#963b37"


def valor(fila, clave):
    return float(fila.get(clave) or "nan")


def leer(carpeta):
    config = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    with (carpeta / "registro_ros_m17.csv").open(newline="", encoding="utf-8-sig") as entrada:
        filas = list(csv.DictReader(entrada))
    if len(filas) < 2:
        raise ValueError(f"Traza ROS 2 incompleta en {carpeta.name}.")
    t = np.array([valor(f, "t_s") for f in filas])
    if np.any(~np.isfinite(t)) or np.any(np.diff(t) <= 0.):
        raise ValueError(f"Sellos inválidos en {carpeta.name}.")
    fases = np.array([int(valor(f, "fase")) for f in filas])
    if fases[-1] < 8:
        raise ValueError(f"Falta el estado terminal de {carpeta.name}.")
    canales = [k.removeprefix("cota_").removesuffix("_Gy") for k in filas[0]
               if k.startswith("cota_") and k.endswith("_Gy")]
    if len(canales) != 9 or "camara" not in canales:
        raise ValueError(f"No se encontraron nueve canales de cota en {carpeta.name}.")
    presupuesto = config["dosis"]["presupuesto_Gy"]
    cotas = {canal: np.array([valor(f, f"cota_{canal}_Gy") for f in filas]) for canal in canales}
    dt = np.diff(np.r_[0., t])
    errores_integracion = {}
    for canal, datos in cotas.items():
        if np.any(~np.isfinite(datos)) or np.min(datos) < -TOL or np.min(np.diff(datos)) < -TOL:
            raise ValueError(f"Cota acumulada no válida en {canal} de {carpeta.name}.")
        tasa = np.array([valor(f, f"tasa_{canal}_Gy_s") for f in filas])
        if np.isfinite(tasa).all():
            inicial = config["dosis"].get("dosis_previa_Gy", {}).get(canal, 0.)
            reproducida = inicial + np.cumsum(dt * np.maximum(tasa, np.r_[tasa[0], tasa[:-1]]))
            errores_integracion[canal] = float(np.max(np.abs(reproducida - datos)))
            if errores_integracion[canal] > TOL:
                raise ValueError(f"La integral conservadora no coincide en {canal} de {carpeta.name}.")
    camara = cotas["camara"]
    reserva = np.array([valor(f, "retorno_camara_Gy") for f in filas])
    xy = np.array([[valor(f, "x_m"), valor(f, "y_m")] for f in filas])
    if not np.all(np.isfinite(xy)):
        raise ValueError("Faltan posiciones de la trayectoria.")
    gamma = np.array([valor(f, "indicacion_Sv_h") if int(valor(f, "lectura_valida")) else np.nan
                      for f in filas])
    vigente = np.isfinite(gamma)
    sellos_gamma = np.array([valor(f, "t_lectura_s") for f in filas])[vigente]
    edades_gamma = np.array([valor(f, "edad_lectura_s") for f in filas])[vigente]
    minimo = config["instrumento"]["minimo"]
    maximo = config["instrumento"]["maximo"]
    gamma_valida = gamma[vigente]
    if not len(gamma_valida) or np.any((gamma_valida < minimo - TOL) | (gamma_valida > maximo + TOL)):
        raise ValueError(f"Lectura gamma fuera del intervalo válido en {carpeta.name}.")
    if (not np.allclose(edades_gamma, t[vigente] - sellos_gamma, rtol=0., atol=TOL)
            or np.min(edades_gamma) < -TOL
            or np.max(edades_gamma) > config["instrumento"]["caducidad_s"] + TOL):
        raise ValueError(f"Una lectura marcada válida tiene sello o edad incompatible en {carpeta.name}.")
    incremento_sonda = np.nan_to_num((gamma[1:] + gamma[:-1]) / 7200., nan=0.) * dt[1:]
    integral_sonda = np.r_[0., np.cumsum(incremento_sonda)]
    integral_ros = np.array([valor(f, "indicacion_acumulada_parcial_Sv") for f in filas])
    error_sonda = float(np.max(np.abs(integral_sonda - integral_ros)))
    if not np.isfinite(error_sonda) or error_sonda > TOL:
        raise ValueError(f"La integral de la sonda no coincide en {carpeta.name}.")

    inspeccion = next((i for i, f in enumerate(filas)
                       if f.get("inspeccion_confirmada", "").lower() in ("true", "1")), None)
    regreso = next((i for i, f in enumerate(filas) if f["modo"] == "retorno"), None)
    evento_regreso = filas[regreso] if regreso is not None else {}
    prevista = {nombre: numero_json(100 * valor(evento_regreso, campo)) for nombre, campo in (
        ("lenta", "utilizacion_proximo_tramo_035"), ("rapida", "utilizacion_proximo_tramo_046"))}
    limite = presupuesto.get("camara", presupuesto["general"])
    error_base = float(np.linalg.norm(xy[-1] - np.array(config["pose_inicial"][:2])))
    maxima = {canal: float(np.max(datos)) for canal, datos in cotas.items()}
    regreso_giro = next((f["motivo"] for f in filas[regreso:] if f["motivo"]), "") if regreso is not None else ""
    if regreso_giro == "reserva_insuficiente" and not any(
            v is not None and v > 100. for v in prevista.values()):
        raise ValueError(f"La retirada por presupuesto carece de una previsión sobre el 100 % en {carpeta.name}.")
    resumen = dict(
        caso=carpeta.name, muestras=len(t), t_inspeccion_s=float(t[inspeccion]) if inspeccion is not None else None,
        t_retorno_s=float(t[regreso]) if regreso is not None else None, t_final_s=float(t[-1]),
        fase_final=int(fases[-1]), motivo_inicio_retorno=regreso_giro, motivo_final=filas[-1]["motivo"],
        error_base_m=error_base, cota_camara_inspeccion_Gy=float(camara[inspeccion]) if inspeccion is not None else None,
        cota_camara_final_Gy=float(camara[-1]),
        cota_camara_inicio_retorno_Gy=float(camara[regreso]) if regreso is not None else None,
        reserva_camara_inicio_retorno_Gy=numero_json(reserva[regreso]) if regreso is not None else None,
        reserva_camara_max_Gy=numero_json(np.nanmax(reserva)),
        cota_mas_reserva_camara_max_Gy=numero_json(np.nanmax(camara + reserva)),
        presupuesto_camara_Gy=limite, lectura_max_Sv_h=float(gamma_valida.max()),
        lectura_tope_Sv_h=maximo, lectura_minima_Sv_h=minimo, lecturas_validas=len(gamma_valida),
        edad_lectura_max_s=float(np.max(edades_gamma)),
        lectura_integrada_final_Sv=float(integral_sonda[-1]), error_integracion_sonda_max_Sv=error_sonda,
        error_integracion_cotas_max_Gy=max(errores_integracion.values(), default=None),
        canales_integracion_cotejados=len(errores_integracion),
        prevision_siguiente_tramo_retorno_pct=prevista, cotas_maximas_Gy=maxima,
        presupuesto_respetado_todos=all(d <= presupuesto.get(c, presupuesto["general"]) + TOL
                                       for c, d in maxima.items()),
        longitud_recorrida_m=float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
        alcance_x_m=float(np.max(xy[:, 0])),
        orden_por_simulink=all(f.get("simulink_m20") == "1" for f in filas),
    )
    return dict(t=t, xy=xy, gamma=gamma, camara=camara, reserva=reserva, limite=limite,
                config=config, resumen=resumen, inspeccion=inspeccion, regreso=regreso)


def numero_json(v):
    return float(v) if np.isfinite(v) else None


def dec(valor, digitos=2):
    return f"{valor:.{digitos}f}".replace(".", ",")


def campo_planta(ax, fig, datos, archivo):
    with np.load(archivo) as campo:
        x, y, z = (campo[k] for k in ("x_m", "y_m", "z_m"))
        if not z[0] <= ALTURA_CAMPO_M <= z[-1]:
            raise ValueError("La altura de la lámina queda fuera de la malla OpenMC.")
        arriba = int(np.searchsorted(z, ALTURA_CAMPO_M))
        if arriba == 0:
            tasa = 10. ** campo["log_visual"][:, :, 0]
        else:
            abajo = arriba - 1
            fraccion = (ALTURA_CAMPO_M - z[abajo]) / (z[arriba] - z[abajo])
            valores = campo["log_visual"]
            tasa = 10. ** ((1. - fraccion) * valores[:, :, abajo] + fraccion * valores[:, :, arriba])
    campo = ax.pcolormesh(x, y, tasa.T, shading="nearest", cmap="cividis",
                         norm=LogNorm(vmin=1.e-2, vmax=1.e5), rasterized=True)
    barra = fig.colorbar(campo, ax=ax, fraction=.052, pad=.033, ticks=[1.e-2, 1, 1.e2, 1.e4, 1.e5],
                        format=LogFormatterMathtext())
    barra.set_label("Tasa [Gy(Si)/h]", labelpad=3)
    for i, d in enumerate(datos):
        xy = d["xy"]
        linea, = ax.plot(*xy.T, color=("white" if i == 0 else "#f3977e"), linewidth=1.75,
                         linestyle="-" if i == 0 else "--", zorder=3+i,
                         label=ETIQUETAS.get(d["resumen"]["caso"], d["resumen"]["caso"]))
        linea.set_path_effects([patheffects.withStroke(linewidth=2.8, foreground="#22324b", alpha=.86)])
        if d["inspeccion"] is not None:
            ax.plot(*xy[d["inspeccion"]], marker="*", markersize=10, markeredgewidth=.75,
                    markerfacecolor="#efad44", markeredgecolor="#31323f", linestyle="none")
        elif d["regreso"] is not None:
            ax.plot(*xy[d["regreso"]], marker="s", markersize=4.5, markeredgewidth=.7,
                    markerfacecolor="#ed967c", markeredgecolor="#31323f", linestyle="none")
    ax.plot(*datos[0]["xy"][0], marker="o", markersize=5.5, markeredgewidth=.7,
            markerfacecolor="white", markeredgecolor="#31323f", linestyle="none", zorder=5)
    ax.annotate("Base", xy=datos[0]["xy"][0], xytext=(8, 3), textcoords="offset points",
                va="bottom", fontsize=7.5, color="white", zorder=6,
                path_effects=[patheffects.withStroke(linewidth=2., foreground="#24334a")])
    ax.set_aspect("equal", adjustable="box")
    ax.set(xlabel=r"$x$ [m]", ylabel=r"$y$ [m]", xlim=(.04, 11.64), ylim=(3.15, 10.8))
    ax.set_title("A  Campo OpenMC a 0,80 m y recorrido", loc="left", fontweight="bold")
    ax.legend(loc="lower right", fontsize=7.1, frameon=True, facecolor="#25334a", edgecolor="none",
              labelcolor="white", handlelength=1.4)
    ax.tick_params(labelsize=8)


def eventos(ax, d):
    for clave, color in (("inspeccion", VERDE), ("regreso", NARANJA)):
        i = d[clave]
        if i is not None:
            ax.axvline(d["t"][i], color=color, linewidth=.75, alpha=.65, dashes=(2, 2), zorder=1)


def lectura(ax, datos):
    for i, d in enumerate(datos):
        nombre = ETIQUETAS.get(d["resumen"]["caso"], d["resumen"]["caso"])
        ax.step(d["t"], d["gamma"], where="post", color=(AZUL, NARANJA)[i],
                linewidth=1.25, label=nombre)
        eventos(ax, d)
    tope = max(d["resumen"]["lectura_tope_Sv_h"] for d in datos)
    ax.axhline(tope, color=ROJO, linestyle="--", linewidth=1.1)
    etiqueta_tope = f"Tope instrumental · {tope:,.0f} Sv/h".replace(",", " ")
    ax.annotate(etiqueta_tope, xy=(.99, tope), xycoords=("axes fraction", "data"), xytext=(0, 2),
                textcoords="offset points", ha="right", va="bottom", color=ROJO, fontsize=7.8)
    ax.set_yscale("log")
    minimo = min(float(np.nanmin(d["gamma"])) for d in datos)
    ax.set_ylim(max(1.e-3, min(1., minimo * .7)), tope * 1.65)
    ax.set(ylabel="Indicación [Sv/h]", xlabel="Tiempo simulado [s]", xlim=(0., max(d["t"][-1] for d in datos) * 1.02))
    ax.set_title(r"B  Lectura Mirion, $\dot{H}^*(10)$", loc="left", fontweight="bold")
    ax.legend(fontsize=7.7, loc="lower right", frameon=False)


def presupuesto(ax, d, letra):
    t, cota, reserva = (d[k] for k in ("t", "camara", "reserva"))
    limite = d["limite"]
    ax.plot(t, cota, color=AZUL, linewidth=1.55, label="Cota acumulada")
    ax.fill_between(t, cota, cota + reserva, where=np.isfinite(reserva), color=VERDE,
                    linewidth=0, alpha=.21, label="Reserva de regreso")
    ax.plot(t, cota + reserva, color=VERDE, linewidth=1.1, dashes=(4, 2))
    ax.axhline(limite, color=ROJO, linewidth=1.1, linestyle="--", label=f"Presupuesto {dec(limite)}")
    eventos(ax, d)
    etiqueta = ETIQUETAS.get(d["resumen"]["caso"], d["resumen"]["caso"])
    ax.set_title(f"{letra}  Cámara · {etiqueta}", loc="left", fontweight="bold")
    ax.set(xlabel="Tiempo simulado [s]", ylabel="Dosis [Gy(Si)]",
           xlim=(0., t[-1] * 1.02), ylim=(0., max(limite, np.nanmax(cota + reserva)) * 1.2))
    ax.legend(fontsize=7.7, loc="upper left", frameon=True, facecolor="white",
              edgecolor="none", framealpha=1.)


def figura(salida, datos, campo):
    plt.rcParams.update({
        "font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif"],
        "mathtext.fontset": "stix", "font.size": 9.5, "axes.spines.right": False,
        "axes.spines.top": False, "axes.titlepad": 8, "savefig.dpi": 210,
    })
    fig = plt.figure(figsize=(7.3, 5.35), constrained_layout=True)
    rejilla = fig.add_gridspec(2, 2, height_ratios=(1., .97))
    mapa, sonda = fig.add_subplot(rejilla[0, 0]), fig.add_subplot(rejilla[0, 1])
    campo_planta(mapa, fig, datos, campo)
    lectura(sonda, datos)
    dosis = [fig.add_subplot(rejilla[1, :])] if len(datos) == 1 else [
        fig.add_subplot(rejilla[1, i]) for i in range(len(datos))]
    for i, (ax, d) in enumerate(zip(dosis, datos)):
        presupuesto(ax, d, "CD"[i])
    formato = FuncFormatter(lambda n, _: f"{n:g}".replace(".", ","))
    for ax in (mapa, sonda, *dosis):
        ax.xaxis.set_major_formatter(formato)
        if ax is not sonda:
            ax.yaxis.set_major_formatter(formato)
        if ax is not mapa:
            ax.grid(axis="y", which="major", color=REJILLA, linewidth=.5)
    fig.savefig(salida, metadata={"Title": "AETHER · Dosimetría y recorrido del JS6300", "Creator": "AETHER"})
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("casos", nargs="+", type=Path)
    parser.add_argument("--salida", required=True, type=Path)
    parser.add_argument("--resumen", type=Path)
    raiz = Path(__file__).resolve().parents[2]
    parser.add_argument("--campo", type=Path, default=raiz / "estudios/js6300_m12/campo_visual.npz")
    args = parser.parse_args()
    if len(args.casos) > 2:
        parser.error("La lámina admite una o dos corridas.")
    datos = [leer(carpeta) for carpeta in args.casos]
    args.salida.parent.mkdir(parents=True, exist_ok=True)
    resumen = args.resumen or args.salida.with_suffix(".json")
    figura(args.salida, datos, args.campo)
    salida = {d["resumen"]["caso"]: d["resumen"] for d in datos}
    resumen.write_text(json.dumps(salida, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
