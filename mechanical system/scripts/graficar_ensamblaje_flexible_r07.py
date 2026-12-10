"""Figuras de los estados críticos del marco elástico R07."""

import argparse
import json
import os
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.graficar_modelado_r07 import COLOR, formato, leer, plt
import numpy as np

PIEZAS = ("CH11", "SU03", "AR10", "AR16")
RAIZ = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(RAIZ))


def formato_decimal(n, digitos):
    return f"{n:.{digitos}f}".replace(".",",")


def escenarios(datos, destino):
    fig, (ax, bx) = plt.subplots(1,2,figsize=(8.3,3.4),layout="constrained",
                                 gridspec_kw={"width_ratios":(1.48,1)})
    secuencias = (*datos["barridos"].values(),{"respuestas":datos["envolvente_impacto"]})
    casos = ("Estática", "Carga inercial", "Impacto")
    colores = (COLOR[0],COLOR[2],COLOR[1])
    x = np.arange(len(PIEZAS))
    for k,(sec, nombre, color) in enumerate(zip(secuencias,casos,colores)):
        u = [sec["respuestas"][c+"_MPa"]["U"] for c in PIEZAS]
        pos = x+(k-1)*.23
        ax.bar(pos,u,.222,label=nombre,color=color)
    ax.axhline(1.,ls="--",lw=1.1,color="#717171",label="Límite de diseño")
    formato(ax,"Perfil","Utilización nominal a fluencia")
    ax.set_xticks(x,PIEZAS)
    ax.legend(loc="upper right",fontsize=8,frameon=True,facecolor="white",framealpha=.92)
    v = [d["respuestas"]["TCP_mm"]["valor"] for d in secuencias]
    barras = bx.barh(np.arange(3),v,color=colores)
    bx.invert_yaxis()
    bx.bar_label(barras, labels=[formato_decimal(n,3) for n in v], padding=3)
    bx.set_xlim(0,max(v)*1.24)
    formato(bx,"Desplazamiento del TCP [mm]","")
    bx.set_yticks(np.arange(3),casos)
    fig.savefig(destino/"ensamblaje_perfiles_r07.png",dpi=270)
    plt.close(fig)


def graficar_impacto(path, datos, destino):
    s = datos["envolvente_impacto"]
    por_fuerza = max(datos["casos_impacto"],key=lambda clave:datos["casos_impacto"][clave]["fuerza_pico_J6_N"])
    casos = {s["TCP_mm"]["caso"]:"Caso de flecha máxima"}
    casos.setdefault(por_fuerza,"Caso de fuerza máxima en J6")
    fig, ejes = plt.subplots(3,len(casos),squeeze=False,sharex=True,sharey="row",figsize=(8.3,5.55),layout="constrained")
    picos = [datos["casos_impacto"][id_]["t_ref_s"]*1e3 for id_ in casos]
    for orden,(id_, titulo) in enumerate(casos.items()):
        d = leer(path/f"impacto_{id_}.csv")
        t = d["t_s"]*1e3
        ax,bx,cx = ejes[:,orden]
        ax.set_title(("Nube de contacto refinada" if "malla_fina" in id_ else
                      "Mesa rígida" if "rigida" in id_ else
                      "Mesa flexible" if "complaciente" in id_ else titulo),loc="left")
        f = np.linalg.norm(np.column_stack([d[f"Fj6_{e}_N"] for e in "xyz"]),axis=1)
        ax.plot(t,f,color=COLOR[1],linewidth=1.4)
        bx.plot(t,d["TCP_mm"],color=COLOR[0],linewidth=1.5)
        for codigo,color in zip(PIEZAS,COLOR):
            cx.plot(t,d[codigo+"_MPa"],color=color,label=codigo,linewidth=1.25)
        if orden == 0:
            cx.legend(ncol=2,frameon=False,loc="upper left",fontsize=8)
        pico = datos["casos_impacto"][id_]["t_ref_s"]*1e3
        for eje in (ax,bx,cx):
            eje.axvline(pico,color="#6d7072",ls=":",lw=.85)
            eje.set_xlim(max(0,min(picos)-22),min(t[-1],max(picos)+88))
        formato(ax,"",r"$\|\mathbf{F}_{J6}\|$ [N]" if orden==0 else "")
        formato(bx,"","Desplazamiento TCP [mm]" if orden==0 else "")
        formato(cx,"Tiempo desde el corte [ms]","Tensión nominal [MPa]" if orden==0 else "")
    fig.savefig(destino/"ensamblaje_impacto_r07.png",dpi=270)
    plt.close(fig)


def graficar_poses(salida, datos, destino):
    os.environ["AETHER_CONFIG_CAD"] = str((salida/"configuracion_cad.json").resolve())
    from cad.orugas6r.simulacion import cadena

    perfiles = json.loads((salida/"perfiles_r07.json").read_text(encoding="utf-8"))["secciones"]
    robot = json.loads((salida/"propiedades_r07.json").read_text(encoding="utf-8"))

    registros = (datos["barridos"]["estatica"]["respuestas"]["TCP_mm"],datos["envolvente_impacto"]["TCP_mm"])
    fig,ejes = plt.subplots(1,2,figsize=(8.3,3.3),layout="constrained",sharex=True,sharey=True)
    for eje,d,rotulo in zip(ejes,registros,("Máxima flecha estática","Máxima flecha en impacto")):
        O,R,_ = cadena(np.radians(d["q_deg"]),robot)
        puntos_previos = None
        for (id_,ax,i), color in zip((("CH11",1,None),("SU03",2,None),("AR10",0,1),("AR16",0,2)),COLOR):
            a,b = np.r_[[perfiles[id_]["min_mm"]],[perfiles[id_]["max_mm"]]]*1e-3
            p,q = (a+b)/2,(a+b)/2
            p[ax],q[ax] = a[ax],b[ax]
            if i is not None:
                p,q = O[i]+R[i]@p,O[i]+R[i]@q
            if puntos_previos is not None:
                eje.plot([puntos_previos[0],p[0]],[puntos_previos[2],p[2]],":",color="#3f494d",lw=1.5)
            if id_ == "CH11":
                puntos_previos = (p+q)/2
                eje.scatter([p[0]],[p[2]],label=id_,color=color,marker="s",s=29,zorder=5)
            else:
                eje.plot([p[0],q[0]],[p[2],q[2]],color=color,label=id_,lw=3)
                puntos_previos = q
        tcp = O[-1]+R[-1][:,0]*robot["tcp_m"]
        eje.plot([q[0],tcp[0]],[q[2],tcp[2]],":",color="#3f494d",lw=1.5)
        eje.scatter([tcp[0]],[tcp[2]],marker="+",color="#191919",s=60,label="TCP")
        eje.set_title(rotulo,loc="left")
        eje.set_aspect("equal")
        formato(eje,"$x_B$ [m]","$z_B$ [m]" if eje == ejes[0] else "")
        eje.set_xlim(-.05,.72)
        eje.set_ylim(.15,1.02)
    ejes[0].legend(loc="lower right",frameon=False,fontsize=8,ncol=2)
    fig.savefig(destino/"ensamblaje_poses_r07.png",dpi=270)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("fuente",type=Path)
    p.add_argument("destino",type=Path)
    a = p.parse_args()
    d = json.loads((a.fuente/"resumen.json").read_text(encoding="utf-8"))
    a.destino.mkdir(parents=True,exist_ok=True)
    plt.rcParams.update({"font.family":"serif","font.serif":["Times New Roman","Liberation Serif"],
                         "mathtext.fontset":"stix","font.size":9.5})
    escenarios(d,a.destino)
    graficar_impacto(a.fuente,d,a.destino)
    graficar_poses(a.salida,d,a.destino)


if __name__ == "__main__":
    main()
