"""Regenera tablas y figuras de la tesis a partir de la configuración, CAD y ensayos."""
import csv
import json
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import FuncFormatter

EL=Path(__file__).resolve().parents[1]
ROOT=EL.parent
MEC=ROOT/"mechanical system/estudios/fase9_e02"
SIM=ROOT/"control cinematica dinamica/estudios/fase9_e02"
SAL=EL/"estudios/e02"


def leer(p):
    return json.loads(p.read_text())


def datos(p):
    return np.genfromtxt(p,delimiter=",",names=True,encoding="utf-8")


def n(x,d=2):
    return ("%.*f"%(d,x)).replace(".",",")


def filas(archivo, valores):
    aux=" \\\\"+"\n"
    (SAL/archivo).write_text(aux.join(" & ".join(map(str,r)) for r in valores)+"\n")


def calcular(p,cad):
    cfg=p["cable"]
    rho=cfg["resistividad_20_ohm_mm2_m"]*(1+cfg["alpha_K"]*(cfg["t_calculo_C"]-20))
    valores=[]
    for t in cad["rutas"]:
        L=t["longitud_ida_diseno_m"]
        R=2*rho*L/t["seccion_mm2"]
        I=t["corriente_A"]
        valores.append(dict(id=t["id"],seccion_mm2=t["seccion_mm2"],longitud_ida_m=L,
                            resistencia_mohm=1000*R,caida_V=I*R,perdida_W=I**2*R,
                            radio_mm=t["radio_acotado_mm"],radio_requerido_mm=t["radio_objetivo_mm"],
                            criterio_corriente=t["corriente_A"]<=t["fuse_A"]<=t["Iz_cota_A"]))
    assert all(x["criterio_corriente"] for x in valores)
    assert all(not x["intersecciones_guia"] for x in cad["rutas"])
    dis=p["convertidor"]
    paux=sum(dis["presupuesto_auxiliar_W"].values())
    control=SIM.parent/"fase8"
    base=leer(control/"resumen_electromecanico.json")
    preliminar=leer(control.parent.parent/"modelos/fase8/parametros_r07.json")
    aux=preliminar["auxiliares"]
    paux_viejo=(aux["lidar_regimen_W"]+aux["camara_5V_W"]/aux["rendimiento_5V"]
                +aux["control_y_comunicaciones_W"])
    factor=preliminar["alimentacion"]["factor_reserva_electrica"]
    calculo=factor*(base["envolventes_W"]["transito_envolvente"]-paux_viejo+paux)
    assert dis["potencia_operacion_W"]>=calculo
    pot=dis["potencia_operacion_W"]/dis["eficiencia_diseno"]
    i=2*pot/(22.4+np.sqrt(22.4**2-4*.09*pot))
    assert i<22.5
    calor=dis["potencia_operacion_W"]*(1/dis["eficiencia_diseno"]-1)
    (SAL/"dimensionamiento_cable.json").write_text(json.dumps(
        {"conductores":valores,"diseno_W":calculo,"potencia_limite_W":dis["potencia_operacion_W"],
         "corriente_pack_A":i,"tension_pack_V":22.4-.09*i,"perdidas_convertidor_W":calor,"resistencia_termica_objetivo_K_W":(95-40)/calor},
        indent=2)+"\n")
    filas("cables_e02.tex",[
        [x["id"],n(x["seccion_mm2"]),n(x["longitud_ida_m"],3),n(x["caida_V"],3),
         n(x["perdida_W"],3),
         "Recto" if x["radio_mm"]>900 else n(x["radio_mm"],1),
         n(x["radio_requerido_mm"],1)]
        for x in valores])
    return valores


def fallos():
    r=leer(SAL/"fallos_e02.json")
    nombres={a["caso"]:a for a in r}
    fmt=FuncFormatter(lambda y,_:f"{y:g}".replace(".",","))
    fig,axs=plt.subplots(2,2,figsize=(7.1,4.75),layout="constrained")
    series=[
        ("Sobrecarga primaria","primario_sobrecarga","Tiempo (s)",1,.28),
        ("Corto primario","primario_corto","Tiempo (ms)",1000,2.1),
        ("Corto auxiliar sin QF3","rama_corto","Tiempo (s)",1,.68),
        ("Corto auxiliar con QF3","rama_corto_selectivo_rapido","Tiempo (s)",1,.34),
    ]
    for e,(nombre,k,xl,esc,fin) in zip(axs.flat,series):
        d=datos(SAL/f"{k}.csv"); base=nombres[k]
        t=(d["t_s"]-base["inicio_falla_s"])*esc
        e.plot(t,d["I_A"],color="#173d55",lw=1.55,label="Corriente")
        e.set(title=nombre,xlabel=xl,ylabel="Corriente (A)",xlim=(-.09*fin,fin))
        if base["retardo_s"] is not None:
            e.axvline(base["retardo_s"]*esc,color="#ad4d30",ls="--",label="Apertura")
            e.legend(loc="upper right",frameon=False,fontsize=8)
        e.grid(axis="y",alpha=.25); e.xaxis.set_major_formatter(fmt)
    fig.savefig(SAL/"fallos_e02.png")
    plt.close(fig)
    labels=("Sobrecarga primaria","Corto primario","Corto con BMS indisponible",
            "Sobrecarga auxiliar","Corto auxiliar","Corto auxiliar, límite bajo",
            "Corto auxiliar con QF3, típico","Corto auxiliar con QF3, lento")
    filas("fallos_e02.tex",[[l,n(x["pico_A"]),x["proteccion"],
                           "—" if x["retardo_s"] is None else n(1000*x["retardo_s"],2),
                           n(x["I2t_A2s"],1)] for l,x in zip(labels,r)])


def navegacion():
    r=leer(SIM/"navegacion_e02.json")
    fig,axs=plt.subplots(2,2,figsize=(7.1,4.65),layout="constrained")
    for i,ax in enumerate(axs[0],1):
        d=datos(SIM/f"navegacion_{i}.csv")
        t=d["t_s"]
        etiquetas=("Obstáculos selectivos","Pérdidas y rearme")
        ax.plot(t,d["v_cmd_m_s"],color="#173d55",lw=1.5,label="Consigna")
        ax.plot(t,d["v_m_s"],color="#ad4d30",ls="--",label="Planta")
        ax.set(ylabel="Velocidad (m/s)",xlabel="Tiempo (s)",title=etiquetas[i-1],ylim=(-.03,.55))
        ax.legend(loc="upper right",frameon=False,fontsize=8,ncol=2)
        e=axs[1,i-1]
        e.step(t,d["modo"],where="post",color="#30675a")
        e.set(ylabel="Estado lógico",xlabel="Tiempo (s)",yticks=range(6),ylim=(-.28,5.4))
    fmt=FuncFormatter(lambda y,_:f"{y:g}".replace(".",","))
    for a in axs.flat:
        a.xaxis.set_major_formatter(fmt); a.yaxis.set_major_formatter(fmt)
        a.grid(axis="y",alpha=.25)
    fig.savefig(SAL/"navegacion_e02.png")
    plt.close(fig)
    filas("navegacion_e02.tex",[[x["caso"],n(1000*x["error_final_m"],1),n(1000*x["error_odom_pico_m"],1),
                                  x["muestras_obstaculo"],x["muestras_dato_vencido"],x["muestras_enclavado"]] for x in r])


def bom(p):
    registros=[]
    e01=leer(ROOT/"mechanical system/cad/orugas6r/potencia_r07.json")
    for id_,campo in (("B1","celda"),("BMS","bms"),("F1","fusible_principal"),("K1","rele"),("RP1","precarga"),("F2/F3","fusibles_rama")):
        r=e01[campo]; registros.append((id_,r["modelo"],r["fuente"]))
    for r in [p["convertidor"],*p["componentes"]]:
        registros.append((r["id"],r["modelo"],r["fuente"]))
    registros.extend((
        ("Kp","Omron G5LE-1A DC24, relé de precarga","https://components.omron.com/us-en/datasheet_pdf/K100-E1.pdf"),
        ("F5","Littelfuse 0997020.WXN MINI 997 20 A y portafusible FHM 30 A","https://www.littelfuse.com/products/fuses-overcurrent-protection/fuses/automotive-fuses/blade-fuses-shunt/mini/997"),
        ("F6","Littelfuse 099707.5WXN MINI 997 7,5 A y portafusible FHM","https://www.littelfuse.com/products/fuses-overcurrent-protection/fuses/automotive-fuses/blade-fuses-shunt/mini/997"),
        ("S1","Hokuyo UST-10LX","https://www.hokuyo-aut.jp/dl/UST-10LX_Specification.pdf"),
        ("S2","Luxonis OAK-D Lite con IMU BMI270","https://docs.luxonis.com/hardware/products/OAK-D%20Lite"),
        ("S6","Kromek GR1-Spectro, candidato a instrumentación gamma","https://www.kromek.com/images/news/100825NewProductLaunch.pdf"),
    ))
    with (SAL/"bom_e02.csv").open("w",newline="") as f:
        w=csv.writer(f); w.writerow(("id","modelo","fuente")); w.writerows(registros)


if __name__=="__main__":
    p=leer(EL/"e02/configuracion_e02.json")
    cad=leer(MEC/"montaje_e02.json")
    assert p["revision"]==cad["revision"]
    plt.rcParams.update({"font.family":"Times New Roman","font.size":10,"figure.dpi":210,
                         "axes.spines.top":False,"axes.spines.right":False})
    valores=calcular(p,cad)
    fallos()
    navegacion()
    bom(p)
    print([(x["id"],round(x["caida_V"],3),x["radio_mm"]) for x in valores])
