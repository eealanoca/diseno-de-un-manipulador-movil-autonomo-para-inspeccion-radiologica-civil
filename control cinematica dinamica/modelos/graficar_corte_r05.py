"""Figura de revisión de los casos de corte con la carga acoplada."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def graficar(salida):
    casos={
        "corte_durante_descenso":("Descenso · cierre nominal","#005f73"),
        "corte_cerca_del_apoyo":("Próximo a mesa · cierre nominal","#bb3e03"),
        "sensibilidad_cierre_lento":("Descenso · cierre lento","#571b7b"),
    }
    fig, (ax, apoyo)=plt.subplots(2,1,figsize=(8.8,7.6),layout="constrained")
    for id_,(label,color) in casos.items():
        with (salida/f"corte_{id_}_r05.csv").open(newline="",encoding="utf-8") as f:
            filas=list(csv.DictReader(f))
        x=[float(z["t_s"])*1000 for z in filas]
        y=[float(z["cota_inferior_m"])*1000-750 for z in filas]
        ax.plot(x,y,lw=2.2,label=label,color=color)
    ax.axhline(0,color="#2a3337",lw=1.5,linestyle="--",label="Plano de mesa")
    ax.set(xlim=(0,230),xlabel="Tiempo desde el corte [ms]",
           ylabel="Separación inferior del portacarga [mm]")
    ax.grid(alpha=.25)
    ax.legend(frameon=False,loc="upper right")

    nombres=("Extensión en reposo","Descenso","Elevación","Máxima energía",
             "Orientación","Cierre lento","Cerca de la mesa")
    resultados=json.loads((salida/"corte_r05.json").read_text(encoding="utf-8"))["casos"][2:]
    for columna, etiqueta, color, desplazamiento in (
        ("margen_solo_orugas_mm","Solo orugas","#9e3c2a",-.18),
        ("margen_min_apoyo_mm","Pies desplegados","#005f73",.18),
    ):
        apoyo.barh([i+desplazamiento for i in range(len(nombres))],
                   [r[columna] for r in resultados],.36,label=etiqueta,color=color)
    apoyo.set(yticks=range(len(nombres)),yticklabels=nombres,
              xlabel="Margen mínimo del centro de presión [mm]")
    apoyo.invert_yaxis()
    apoyo.axvline(0,color="#2a3337",lw=1.)
    apoyo.grid(axis="x",alpha=.25)
    apoyo.legend(frameon=False,loc="lower left",bbox_to_anchor=(0,1.),ncol=2)
    fig.savefig(salida/"corte_r05.png",dpi=175)
    plt.close(fig)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    graficar(p.parse_args().salida)
