"""Cálculo de fuente seleccionada y figuras del ensayo nativo coordinado."""
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import FuncFormatter

from evaluar_r07 import RAIZ, ESTUDIO, bateria, leer_csv, leer_json

MEC = RAIZ / "mechanical system"
POTENCIA = MEC / "estudios" / "fase8_potencia"
TRAZAS = ESTUDIO.parent / "fase8_coordinado"


def guardar(ruta, datos):
    ruta.write_text(json.dumps(datos, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def analisis_fuente(p, datos_r07):
    celda, bms, fusible, hip = (
        p["celda"], p["bms"], p["fusible_principal"], p["ajuste_fuente"],
    )
    ns, np_ = celda["serie"], celda["paralelo"]
    r_celdas = ns / np_ * hip["resistencia_celda_dc_estimada_ohm"]
    r_total = r_celdas + bms["resistencia_max_ohm"] + hip["resistencia_cable_y_contactos_ohm"]
    np.testing.assert_allclose(r_total, hip["resistencia_diseno_ohm"])
    P = datos_r07["dimensionamiento"]["potencia_bus_diseno_W"]
    I, V = bateria(P, {
        "rendimiento_cccc": hip["eficiencia"], "voc_min_V": hip["voc_min_V"],
        "resistencia_paquete_y_cable_ohm": r_total,
    })
    v_nom = ns * celda["nominal_V"]
    v_carga = ns * celda["carga_V"]
    e_min = v_nom * np_ * celda["minimo_Ah"]
    p_traccion = datos_r07["envolventes_W"]["transito_envolvente"]
    i_frenos = sum(d["I_frio_A"] for d in datos_r07["frenos"].values())
    resultado = {
        "revision": p["revision"], "configuracion": f"{ns}S{np_}P",
        "tension_nominal_V": v_nom, "tension_tope_carga_V": v_carga,
        "capacidad_minima_Ah": np_ * celda["minimo_Ah"],
        "capacidad_tipica_Ah": np_ * celda["tipico_Ah"],
        "energia_minima_nominal_Wh": e_min,
        "energia_minima_util_Wh": e_min * hip["fraccion_energia"],
        "autonomia_cota_min": e_min * hip["fraccion_energia"] * hip["eficiencia"] * 60 / p_traccion,
        "resistencia_estimada_ohm": r_total,
        "potencia_bus_diseno_W": P, "corriente_pack_A": float(I), "tension_pack_V": float(V),
        "corriente_celda_A": float(I / np_), "corriente_freno_pulso_A": i_frenos,
        "corriente_aux_arranque_A": datos_r07["envolventes_W"]["arranque_auxiliares"] / 24,
        "fusible_admisible_con_margen_A": fusible["corriente_A"] * hip["factor_termico_fusible"],
        "resistencia_minima_fuente_para_interrupcion_ohm": v_carga / fusible["interrupcion_A_32V"],
        "comprobaciones": {
            "margen_tension": bool(V >= hip["entrada_min_V"]),
            "corriente_bms": bool(I < bms["continua_A"]),
            "corriente_celda": bool(I / np_ < celda["continua_A"]),
            "fusible_termico": bool(I < fusible["corriente_A"] * hip["factor_termico_fusible"]),
        },
    }
    assert all(resultado["comprobaciones"].values())
    return resultado


def graficar(ruta, salida):
    d = leer_csv(ruta)
    t = d["t_s"]
    marcas = FuncFormatter(lambda x, _: f"{x:g}".replace(".", ","))
    plt.rcParams.update({"font.family":"Times New Roman","font.size":11,"figure.dpi":220,
                         "axes.spines.top":False,"axes.spines.right":False})
    fig, axs = plt.subplots(3, 2, figsize=(7.25, 6.80), layout="constrained", sharex=True)
    azul, naranja, verde = "#163d52", "#a0492c", "#2f6355"
    par = {"color":azul,"lw":1.5}
    ref = {"color":naranja,"lw":1.15,"ls":"--"}
    a, b, c, e, f, g = axs.ravel()
    a.plot(t,d["x_m"],label="Simscape",**par)
    a.plot(t,d["ref_x_m"],label="Referencia",**ref)
    a.set(ylabel="Avance (m)",ylim=(-.05,1.80))
    b.plot(t,np.rad2deg(d["yaw_rad"]),**par)
    b.plot(t,np.rad2deg(d["ref_yaw_rad"]),**ref)
    b.set(ylabel="Guiñada (°)")
    c.plot(t,d["error_tcp_m"]*1000,color=azul,label="Efector")
    c.plot(t,d["error_base_m"]*1000,color=verde,label="Base",ls="--")
    c.set(ylabel="Error de posición (mm)",ylim=(-.06,3.18))
    e.plot(t,d["par_I_Nm"],label="Izquierda",**par)
    e.plot(t,d["par_D_Nm"],label="Derecha",**ref)
    e.set(ylabel="Par de oruga (N·m)",ylim=(-3.4,3.9))
    f.plot(t,d["potencia_W"],color=azul)
    f.set(ylabel="Potencia de bus (W)",xlabel="Tiempo (s)")
    g.step(t,d["traccion"],where="post",label="Tracción",color=azul)
    g.step(t,d["manipulacion"],where="post",label="Brazo",color=verde,ls="--")
    g.set(ylabel="Permiso",xlabel="Tiempo (s)",yticks=(0,1),ylim=(-.08,1.35))
    for eje in axs.ravel():
        eje.grid(axis="y",alpha=.25)
        eje.xaxis.set_major_formatter(marcas)
        eje.yaxis.set_major_formatter(marcas)
    for eje in (a,c,e,g):
        eje.legend(loc="upper left",frameon=False,ncol=2,fontsize=9)
    fig.savefig(salida)
    plt.close(fig)


def numero(x, d=2):
    return f"{x:.{d}f}".replace(".", ",")


def magnitudes(ruta, x, sim, cad):
    campos = {
        "PackEnergia":(x["energia_minima_util_Wh"],1),
        "PackAutonomia":(x["autonomia_cota_min"],2),
        "PackCorriente":(x["corriente_pack_A"],2),
        "PackTension":(x["tension_pack_V"],2),
        "CeldaCorriente":(x["corriente_celda_A"],2),
        "CadMasa":(cad["base"]["masa"],3),
        "CadPares":(cad["pares_comprobados"],0),
    }
    if sim:
        campos.update({
            "EnsayoTiempo":(sim["duracion_s"],2),
            "BaseErrorPico":(sim["error_base_pico_m"]*1000,2),
            "BaseErrorFinal":(sim["error_base_final_m"]*1000,2),
            "GuinadaPico":(sim["error_guinada_pico_deg"],2),
            "TcpErrorPico":(sim["error_tcp_pico_m"]*1000,2),
            "TcpErrorFinal":(sim["error_tcp_final_m"]*1000,2),
            "JuntaEstiba":(sim["error_estiba_en_traccion_deg"],3),
            "PotenciaPico":(sim["potencia_bus_pico_W"],1),
            "EnergiaEnsayo":(sim["energia_bus_Wh"],3),
            "BateriaEnsayo":(sim["tension_bateria_min_V"],2),
            "ParTraccion":(max(sim["par_orugas_pico_Nm"]),2),
        })
    texto = "".join(r"\newcommand{\eoh" + k + "}{" + numero(v,d) + "}\n"
                    for k,(v,d) in campos.items())
    ruta.write_text(texto,encoding="utf-8")


if __name__ == "__main__":
    p=leer_json(MEC/"cad"/"orugas6r"/"potencia_r07.json")
    fuente=analisis_fuente(p,leer_json(ESTUDIO/"resumen_electromecanico.json"))
    guardar(POTENCIA/"seleccion_potencia.json",fuente)
    cad=leer_json(POTENCIA/"integracion_potencia.json")
    validacion=TRAZAS/"verificacion_coordinado_e01.json"
    sim=leer_json(validacion) if validacion.is_file() else None
    if sim:
        assert sim["sha256_urdf"]==cad["sha256_urdf"]
        graficar(TRAZAS/"maniobra_2kg_e01.csv",TRAZAS/"control_coordinado_e01.png")
    magnitudes(TRAZAS/"magnitudes_e01.tex",fuente,sim,cad)
    print(json.dumps(fuente,ensure_ascii=False,indent=2))
