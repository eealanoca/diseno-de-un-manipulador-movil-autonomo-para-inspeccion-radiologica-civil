"""Cotejo de las dos corridas M17 y figura de resultados para la tesis."""

import argparse
import json
from pathlib import Path

import numpy as np

from verificar_ros import cargar, numerica, verificar

CASOS = ("nominal", "perdida")


def analizar(raiz, caso):
    fuente = raiz / caso
    resumen = verificar(fuente)
    filas = cargar(fuente, "registro_ros_m17.csv")
    cfg = json.loads((fuente / "parametros.json").read_text())
    datos = {k: numerica(filas,k) for k in (
        "t_s","x_m","y_m","v_m_s","v_medida_m_s","lectura_valida",
        "indicacion_Sv_h","referencia_instrumento_Sv_h","cota_camara_Gy","retorno_camara_Gy")}
    resumen["saturaciones"] = sum(f["estado_lectura"] == "saturado" for f in filas)
    resumen["motivo"] = filas[-1]["motivo"]
    if caso == "perdida":
        assert resumen["motivo"] == "retirada_lectura_perdida", resumen
        resumen["coste_regreso_camara_Gy"] = float(
            datos["cota_camara_Gy"][-1] - resumen["dosis_camara_al_detectar_Gy"])
    return resumen, datos, cfg


def graficar(raiz, resultados):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.family":"Times New Roman","font.size":10,
                         "axes.spines.top":False,"axes.spines.right":False,"pdf.fonttype":42})
    azul, terracota, oscuro = "#24628c", "#ac4c2d", "#263b46"
    fig, ax = plt.subplots(2,2,figsize=(8,4.85),layout="constrained")
    normal, d0, cfg = resultados["nominal"]
    fallo, d, _ = resultados["perdida"]
    t = d["t_s"]
    valido = d["lectura_valida"] == 1
    ix = int(np.searchsorted(t,fallo["deteccion_s"]-1e-8))
    ax[0,0].plot(d0["x_m"],d0["y_m"],color=azul,lw=1.5,label="Misión nominal")
    ax[0,0].plot(d["x_m"][:ix+1],d["y_m"][:ix+1],color=terracota,lw=2.2,label="Misión con fallo")
    ax[0,0].plot(d["x_m"][ix:],d["y_m"][ix:],color=terracota,lw=1.3,ls="--")
    ax[0,0].scatter(*fallo["pose_deteccion_m"], s=36, color=terracota,zorder=4)
    ax[0,0].scatter(*cfg["pose_inicial"][:2],s=32,color=oscuro,zorder=4)
    ax[0,0].annotate("Base",cfg["pose_inicial"][:2],xytext=(6,2),textcoords="offset points")
    ax[0,0].annotate("Retirada",fallo["pose_deteccion_m"],xytext=(-3,-12),
                     textcoords="offset points",ha="right",color=terracota)
    ax[0,0].set(title="Trayectoria de AETHER",xlabel="x [m]",ylabel="y [m]",aspect="equal")
    ax[0,0].legend(loc="lower right",frameon=False)

    ax[0,1].plot(d0["t_s"],d0["referencia_instrumento_Sv_h"],color="#829699",lw=1.,label="Campo convertido")
    ax[0,1].plot(d0["t_s"],d0["indicacion_Sv_h"],color=azul,lw=1.3,label="Indicación nominal")
    ax[0,1].plot(t,np.where(valido,d["indicacion_Sv_h"],np.nan),color=terracota,lw=1.3,label="Indicación con fallo")
    ax[0,1].axhline(cfg["instrumento"]["maximo"],c=oscuro,lw=.65,ls=":")
    ax[0,1].text(125,cfg["instrumento"]["maximo"]-45,"Límite de rango",ha="right",va="top",color=oscuro)
    ax[0,1].set(title="Respuesta de la sonda gamma",xlabel="Tiempo [s]",ylabel="Tasa H*(10) [Sv/h]",ylim=(0,1070))
    ax[0,1].legend(loc="upper left",frameon=False)

    zoom = (t >= fallo["inyeccion_s"]-1.4) & (t <= fallo["deteccion_s"]+1.8)
    ax[1,0].step(t[zoom],d["v_m_s"][zoom],c=terracota,lw=1.5,where="post",label="Consigna")
    ax[1,0].plot(t[zoom],d["v_medida_m_s"][zoom],c=oscuro,lw=1.2,label="Velocidad de planta")
    ax[1,0].axvspan(fallo["inyeccion_s"],fallo["deteccion_s"],color=terracota,alpha=.13)
    for clave in ("inyeccion_s","deteccion_s"):
        ax[1,0].axvline(fallo[clave],c=terracota,lw=.75,ls=":")
    ax[1,0].set(title="Corte, detección y orden de parada",xlabel="Tiempo [s]",ylabel="Velocidad [m/s]")
    ax[1,0].legend(loc="upper right",frameon=False)

    for caso, c, leyenda in (("nominal",azul,"Nominal"),("perdida",terracota,"Con fallo")):
        _, datos, _ = resultados[caso]
        ax[1,1].plot(datos["t_s"],datos["cota_camara_Gy"],c=c,lw=1.45,label=leyenda)
    ax[1,1].plot(t,d["cota_camara_Gy"]+d["retorno_camara_Gy"],c=terracota,ls="--",lw=1.)
    ax[1,1].axhline(cfg["dosis"]["presupuesto_Gy"]["camara"],c=oscuro,lw=.65,ls=":")
    ax[1,1].set(title="Dosis de control en cámara",xlabel="Tiempo [s]",ylabel="Dosis [Gy(Si)]",ylim=(0,6.6))
    ax[1,1].legend(loc="upper left",bbox_to_anchor=(0.,.85),frameon=False)
    for panel in ax.flat:
        panel.grid(alpha=.23,color="#91a4ac")
        panel.set_axisbelow(True)
    fig.savefig(raiz/"respuesta_perdida.pdf")
    plt.close(fig)


def escribir_resultados(raiz, resultados, docs):
    resumen = {k:v[0] for k,v in resultados.items()}
    (raiz/"resultado_m17.json").write_text(json.dumps(resumen,indent=2,ensure_ascii=False,default=lambda n: n.item())+"\n")
    n,p = resumen["nominal"],resumen["perdida"]
    def fmt(x, dec=2):
        return format(x, f".{dec}f").replace(".",",")
    def cota(r):
        return fmt(r["dosis_por_equipo_Gy"]["camara"],3)
    texto = r"""
\begin{table}[H]
\centering
\caption{Verificación M17 en el JS6300 con 2 kg en estiba.}
\label{tab:m17-resultados}
\begin{tabular}{@{}lrrr@{}}
\toprule
Ensayo & Tiempo [s] & Cámara [Gy(Si)] & Error de retorno [mm] \\
\midrule
"""
    for etiqueta, r in (("Inspección M17",n),("Pérdida en marcha",p)):
        texto += f"{etiqueta} & {fmt(r['tiempo_s'])} & {cota(r)} & {fmt(r['retorno_mm'])} " + r"\\" + "\n"
    texto += r"""\bottomrule
\end{tabular}
\end{table}
"""
    texto += (
        f"La indicación pico nominal fue {fmt(n['tasa_indicada_pico_Sv_h'],1)} Sv/h. "
        f"El fallo se inyectó a los {fmt(p['inyeccion_s'],1)} s con el robot a "
        f"{fmt(p['velocidad_inyeccion_m_s'],3)} m/s. El último sello fue "
        f"{fmt(p['ultima_lectura_s'],1)} s. La orden pasó a cero a los "
        f"{fmt(p['deteccion_s'],1)} s y el regreso se habilitó "
        f"a los {fmt(p['inicio_orden_retirada_s'],1)} s. Entre el corte y su detección "
        f"recorrió {fmt(100*p['avance_sin_paquetes_m'],1)} cm. "
        f"La reserva de cámara al detectar el fallo fue de {fmt(p['reserva_camara_al_detectar_Gy'],3)} Gy(Si) "
        f"frente a {fmt(p['coste_regreso_camara_Gy'],3)} Gy(Si) registrados "
        "durante la retirada por el modelo.\n"
    )
    (docs/"js6300_m17_resultados.tex").write_text(texto,encoding="utf-8")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("raiz",type=Path)
    p.add_argument("latex",type=Path)
    args=p.parse_args()
    resultados = {k: analizar(args.raiz, k) for k in CASOS}
    escribir_resultados(args.raiz,resultados,args.latex)
    graficar(args.raiz,resultados)
