"""Extrae balances y cortes de los casos E04 sin regenerar la solución nativa."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import findfont
from matplotlib.ticker import FuncFormatter
import numpy as np
from scipy.interpolate import griddata

from balance_termico import Condicion, termica
from caso_foam import CONFIG, DUCT, FAN, HS, RHO
from caso_interior import OBSTACULOS, resumen_interior
from leer_foam import resumen

P = CONFIG["ensayo"]
N = FAN["velocidad_rpm"]
N_MIN = N - FAN["tolerancia_rpm"]
font = "Times New Roman"
findfont(font, fallback_to_default=False)
plt.rcParams.update({"font.family": font, "font.size": 10, "pdf.fonttype": 42,
                     "axes.spines.top": False, "axes.spines.right": False})
fmt = FuncFormatter(lambda x, _: f"{x:g}".replace(".", ","))


def curvas(q, rpm):
    curva = np.array(FAN["curva_m3_min_Pa"])
    razon = rpm/N
    dp = np.interp(q*.06/razon, curva[:,0], curva[:,1])
    return dp*razon**2*RHO/FAN["densidad_referencia_kg_m3"]


def dec(n, k=2):
    return f"{n:.{k}f}".replace(".", "{,}")



def interpolar(x, y, values, xx, yy, mask):
    points = np.column_stack([x,y])
    field = griddata(points, values, (xx,yy), method="linear")
    missing = ~np.isfinite(field) & ~mask
    if missing.any():
        field[missing] = griddata(points, values, (xx[missing],yy[missing]), method="nearest")
    return np.ma.masked_where(mask, field)

def campo_ducto(datos, campos, destino):
    positions = campos["C"]*1000
    dist = abs(positions[:,2]-9.5)
    selected = dist < 1.03
    s,b,_ = positions[selected].T
    entrada, sink = datos["entrada_ducto_C"], datos["disipador_C"]
    temp = entrada+(sink-entrada)*campos["theta"][selected]
    u = campos["U"][selected,0]
    fig, ax = plt.subplots(1,2,figsize=(9.4,3.3),layout="constrained")
    s0,s1,fin_i,fin_o,s4 = DUCT["estaciones_mm"]
    ancho = HS["ancho_mm"]
    xx,yy = np.meshgrid(np.linspace(s0,s4,430), np.linspace(-ancho/2,ancho/2,250))
    ancho_local = np.interp(xx,[s0,s1,s4],[DUCT["abertura_entrada_mm"],ancho,ancho])
    bloqueado = abs(yy)>ancho_local/2
    for aleta in HS["centros_aleta_mm"]:
        bloqueado |= (xx>=fin_i) & (xx<=fin_o) & (abs(yy-aleta)<HS["espesor_aleta_mm"]/2)
    for a,f,paleta,unidad in zip(ax,(u,temp),("viridis","inferno"),
                                ("Velocidad axial (m/s)","Temperatura (°C)")):
        field = interpolar(s,b,f,xx,yy,bloqueado)
        image = a.pcolormesh(xx,yy,field,cmap=paleta,shading="nearest",rasterized=True)
        a.axvline(-HS["longitud_mm"]/2,ls=":",color="gray",lw=.6)
        a.axvline(HS["longitud_mm"]/2,ls=":",color="gray",lw=.6)
        a.set(xlabel="Eje del conducto, s (mm)", ylabel="Coordenada transversal, b (mm)",
              xlim=(DUCT["estaciones_mm"][0]-2,DUCT["estaciones_mm"][-1]+2),ylim=(-31,31))
        a.set_aspect("equal")
        a.yaxis.set_major_formatter(fmt)
        fig.colorbar(image,ax=a,shrink=.82,label=unidad,format=fmt)
    fig.savefig(destino/"flujo_e04.pdf",dpi=240)
    plt.close(fig)


def balances(casos, temperaturas, mapa, interior, destino):
    fig, ax = plt.subplots(1,2,figsize=(9.4,3.35),layout="constrained")
    qf=np.array([c["q_outlet_L_s"] for c in casos])
    pf=np.array([c["delta_p_total_Pa"] for c in casos])
    potencia=np.log(pf[0]/pf[1])/np.log(qf[0]/qf[1])
    q=np.linspace(0,10.166,240)
    ax[0].plot(q,curvas(q,N),color="#244c8a",label="Fabricante, 16 500 r/min")
    ax[0].plot(q,curvas(q,N_MIN),color="#806656",ls="--",label="Escalado, 14 500 r/min")
    qe=np.linspace(0,9,120)
    ax[0].plot(qe,pf[0]*(qe/qf[0])**potencia,color="#166a55",label="Conducto + rejillas (ajuste)")
    ax[0].scatter(qf,pf,color="#166a55",marker="D",zorder=3,label="Puntos simulados")
    ax[0].set(xlabel="Caudal (L/s)",ylabel="Incremento de presión (Pa)",ylim=(0,450),xlim=(0,10.25))
    ax[0].legend(frameon=False,fontsize=8.2)
    for x,y in zip(qf,pf):
        ax[0].annotate(f"{x:.2f}".replace(".",","),(x,y),xytext=(2,7),
                       textcoords="offset points",fontsize=8)
    col=["#3c668b","#b96c31"]
    keys=("carcasa_C","cartucho_C","disipador_C","aire_interior_medio_C","salida_ducto_ponderada_C")
    labels=("Carcasa U1","Cartucho","HBL210","Aire interior¹","Salida ducto")
    for i,sol in enumerate(temperaturas):
        y=[sol[k] for k in keys]
        ax[1].barh(np.arange(5)+(.18 if i else -.18),y,height=.32,color=col[i],
                   label=("Tolerancias" if i else "Nominal"))
    ax[1].axvline(P["limite_carcasa_C"],color="#9c332c",ls=":",lw=1.2,label="Límite de carcasa")
    ax[1].set(xlabel="Temperatura (°C)",yticks=np.arange(5),yticklabels=labels,xlim=(38,100))
    ax[1].invert_yaxis()
    ax[1].legend(loc="lower right",frameon=False,fontsize=8.2)
    fig.savefig(destino/"balance_e04.pdf",dpi=240)
    plt.close(fig)

    fig, ax = plt.subplots(1,2,figsize=(9.4,3.25),layout="constrained")
    yp,zp,tp=mapa
    tp = tp.filled(temperaturas[0]["cartucho_C"])
    g = ax[0].pcolormesh(yp*1000,zp*1000,tp,cmap="inferno",shading="nearest",rasterized=True)
    ax[0].set(xlabel="Y del CAD (mm)",ylabel="Z del CAD (mm)")
    ax[0].set_aspect("equal")
    fig.colorbar(g,ax=ax[0],label="Mamparo y cartucho (°C)",format=fmt)
    p=interior["C"]*1000
    yc=min(p[p[:,1]>0,1])
    elegir=np.isclose(p[:,1],yc)
    x,_,z=p[elegir].T

    def solidos(xx,zz):
        bloqueado=np.zeros(xx.shape,dtype=bool)
        for (x0,y0,z0),(x1,y1,z1) in OBSTACULOS:
            if y0<=yc<=y1:
                bloqueado |= (x0<=xx) & (xx<=x1) & (z0<=zz) & (zz<=z1)
        return bloqueado

    xx,zz=np.meshgrid(np.linspace(-190,170,430),np.linspace(38,208,220))
    ti=interpolar(x,z,interior["T"][elegir],xx,zz,solidos(xx,zz))
    g=ax[1].pcolormesh(xx,zz,ti,cmap="inferno",shading="nearest",rasterized=True)
    xq,zq=np.meshgrid(np.linspace(-175,157,19),np.linspace(48,199,10))
    mask=solidos(xq,zq)
    u=interior["U"][elegir]
    uq=interpolar(x,z,u[:,0],xq,zq,mask)
    wq=interpolar(x,z,u[:,2],xq,zq,mask)
    ax[1].quiver(xq,zq,uq,wq,color="#def4ec",scale=1.8,width=.003,
                 headwidth=4,headlength=4)
    ax[1].set(xlabel="X del CAD (mm)",ylabel="Z del CAD (mm)",xlim=(-190,170),ylim=(38,208))
    ax[1].set_aspect("equal")
    fig.colorbar(g,ax=ax[1],label="Aire interior (°C)",format=fmt)
    fig.savefig(destino/"gabinete_e04.pdf",dpi=240)
    plt.close(fig)


def exportar(carpeta, destino):
    ruta = ("fv_punto", "fv_sens_f", "fv_nom_m", "fv_nom_f")
    dados, campos = zip(*(resumen(carpeta/k) for k in ruta))
    nominal = Condicion("Nominal",P["potencia_salida_W"],P["rendimiento"],
                       P["perdidas_accesorias_internas_W"])
    acotado = Condicion("Tolerancias",P["potencia_salida_W"],P["rendimiento_sensibilidad"],
                        P["perdidas_accesorias_internas_W"],
                        h_exterior=4.8,resistencia_brida=.30,contacto_extra=.024,multiplicador_UA=.90)
    escenarios, mapas = zip(termica(nominal,dados[0]),termica(acotado,dados[1]))
    interior, fi = resumen_interior(carpeta/"interior_fino")
    i_old,_ = resumen_interior(carpeta/"interior_fino",330)
    parcial = {}
    for key,rpm,step,datos in zip(ruta[:2],(N,N_MIN),(320,368),dados):
        previo,_ = resumen(carpeta/key,step)
        parcial[key] = {
            "residuo_curva_ventilador_Pa":float(curvas(datos["q_outlet_L_s"],rpm)-datos["delta_p_total_Pa"]),
            "variacion_dp_pct":100*abs(previo["delta_p_total_Pa"]/datos["delta_p_total_Pa"]-1),
            "variacion_UA_pct":100*abs(previo["UA_por_pared_W_K"]/datos["UA_por_pared_W_K"]-1)}
    assert all(f["residuo_volumetrico_pct"] < .01 and f["error_balance_termico_pct"] < 2 for f in dados)
    assert all(abs(f["residuo_curva_ventilador_Pa"]) < 8 for f in parcial.values())
    assert interior["flujo_frontera_kg_s"] < 1e-12
    assert max(a["carcasa_C"] for a in escenarios)<P["limite_carcasa_C"]
    resultado = {"ducto":dict(zip(ruta,dados)),"carcasa":list(escenarios),
                 "punto_ventilador":parcial,"interior":interior,
                 "interior_cambio_media_C":abs(interior["temperatura_media_C"]-i_old["temperatura_media_C"]),
                 "interior_cambio_pico_m_s":abs(interior["velocidad_pico_m_s"]-i_old["velocidad_pico_m_s"])}
    (destino/"resultados_e04.json").write_text(json.dumps(resultado,indent=2)+"\n")
    yy,zz,tt=mapas[0]
    fields = {f"{label}_{key}":v for label,f in zip(("nom","tol","medio","fino","cerrado"),(*campos,fi))
              for key,v in f.items()}
    np.savez_compressed(destino/"campos_e04.npz",**fields,mamparo_y=yy,mamparo_z=zz,
                        mamparo_T=tt.filled(escenarios[0]["cartucho_C"]))
    campo_ducto(escenarios[0],campos[0],destino)
    balances(dados[:2],escenarios,mapas[0],fi,destino)
    valores = (
        ("Caudal exterior (L/s)",*[a["q_outlet_L_s"] for a in dados[:2]]),
        ("Pérdida total de presión (Pa)",*[a["delta_p_total_Pa"] for a in dados[:2]]),
        ("Pérdida térmica de U1 (W)",*[a["perdidas_U1_W"] for a in escenarios]),
        ("Carcasa U1 (°C)",*[a["carcasa_C"] for a in escenarios]),
        ("Cartucho (°C)",*[a["cartucho_C"] for a in escenarios]),
        ("Disipador (°C)",*[a["disipador_C"] for a in escenarios]),
        ("Aire interior medio, red (°C)",*[a["aire_interior_medio_C"] for a in escenarios]),
        ("Salida ponderada del conducto (°C)",*[a["salida_ducto_ponderada_C"] for a in escenarios]),
        ("Calor evacuado por el conducto (W)",*[a["calor_ducto_W"] for a in escenarios]),
        ("Margen de carcasa (K)",*[P["limite_carcasa_C"]-a["carcasa_C"] for a in escenarios]),
    )
    lineas=["% Generado por resultados.py, E04.",r"\def\filastemperaturaseiv{"]
    for nombre,a,b in valores:
        lineas.append(f"{nombre} & ${dec(a)}$ & ${dec(b)}$ "+r"\\")
    lineas.append("}")
    (destino/"tabla_termica_e04.tex").write_text("\n".join(lineas)+"\n")
    print(json.dumps(resultado,indent=2))


if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("casos",type=Path)
    p.add_argument("destino",type=Path)
    a=p.parse_args()
    exportar(a.casos,a.destino)
