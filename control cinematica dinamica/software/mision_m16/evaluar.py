"""Coteja los registros del lazo real ROS–Gazebo y prepara tablas y gráficas."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from dosimetro import Dosimetro

CASOS = ("nominal", "reserva_baja", "sin_soporte")
TITULOS = ("Inspección", "Retirada anticipada", "Malla sin cobertura")
COLORES = ("#174a76", "#a7431d")


def leer_csv(ruta):
    with ruta.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def serie(tabla, nombre):
    return np.array([float(r[nombre]) if r.get(nombre) else np.nan for r in tabla])


def evaluar_caso(raiz, caso, repo):
    carpeta = raiz / caso
    config = json.loads((carpeta / "parametros.json").read_text())
    ros = leer_csv(carpeta / "registro_ros_m16.csv")
    gz = leer_csv(carpeta / "lazo_gazebo.csv")
    recursos_s, recursos_kib = (carpeta / "recursos_m16.time").read_text().split()
    t = serie(ros, "t_s")
    v = serie(ros, "v_medida_m_s")
    posiciones = np.transpose([serie(ros, "x_m"), serie(ros, "y_m")])
    recorridos = np.r_[0., np.cumsum(np.linalg.norm(np.diff(posiciones, axis=0), axis=1))]
    datos = config["dosis"]
    presupuesto = datos["presupuesto_Gy"]
    campo = repo / config["campo_openmc"]
    assert hashlib.sha256(campo.read_bytes()).hexdigest() == config["sha256_campo_openmc"], caso
    modelo = Dosimetro(campo, k_sigma=datos["k_sigma"],
                      tasa_sin_soporte_Gy_s=datos["tasa_sin_soporte_Gy_s"])
    nombres = modelo.nombres
    poses = np.column_stack([serie(ros, variable) for variable in ("x_m","y_m","z_m","yaw_rad")])
    muestras = modelo.medir(poses)

    assert len(ros) == len(gz) > 0, caso
    for variable in ("t_s", "v_m_s", "w_rad_s", "fase", "x_m", "y_m"):
        assert np.allclose(serie(ros, variable), serie(gz, variable), atol=1e-8, rtol=1e-9), (caso, variable)
    assert np.allclose(serie(ros, "t_dosimetro_s"), t, atol=1e-8, rtol=0), caso
    assert np.allclose(np.diff(t), config["periodo_control_s"], atol=1e-8), caso
    for indice, nombre in enumerate(nombres):
        assert np.allclose(serie(ros, f"tasa_cota_{nombre}_Gy_s"),
                           muestras.cota_Gy_s[:,indice], atol=1e-10, equal_nan=True), (caso, nombre)
        assert np.array_equal(serie(ros, f"soporte_{nombre}"), muestras.soporte[:,indice]), (caso, nombre)
    fin = ros[-1]
    retroceso = next((i for i, r in enumerate(ros) if r["modo"] == "retorno"), len(ros)-1)
    r = {
        "fase_final": int(fin["fase"]),
        "motivo": fin["motivo"],
        "inspeccion": bool(int(fin["inspeccion"])),
        "consignas": len(ros),
        "tiempo_s": float(t[-1]),
        "distancia_total_m": float(recorridos[-1]),
        "distancia_hasta_retorno_m": float(recorridos[retroceso]),
        "tiempo_hasta_retorno_s": float(t[retroceso]),
        "punto_retorno_m": posiciones[retroceso].tolist(),
        "distancia_min_bastidor_m": float(np.linalg.norm(posiciones-config["objetivo"][:2], axis=1).min()),
        "error_base_m": float(np.linalg.norm(posiciones[-1]-config["pose_inicial"][:2])),
        "max_velocidad_medida_m_s": float(np.max(np.abs(v))),
        "edad_max_lidar_s": float(serie(ros,"edad_lidar_s").max()),
        "edad_max_camara_s": float(serie(ros,"edad_camara_s").max()),
        "recursos_s": float(recursos_s),
        "rss_max_kib": int(recursos_kib),
    }
    assert r["edad_max_lidar_s"] <= .32 and r["edad_max_camara_s"] <= .43, r
    if caso == "sin_soporte":
        assert (r["fase_final"] == 12 and r["distancia_total_m"] == 0.
                and r["motivo"] == "dosimetria_no_disponible"), r
        assert np.all(serie(ros,"v_m_s") == 0.), r
        r["canales_invalidos"] = [n for n in nombres if not np.isfinite(serie(ros, f"tasa_cota_{n}_Gy_s")[-1])]
        return r, ros

    assert r["fase_final"] == 8 and r["error_base_m"] <= config["dosis"]["tolerancia_base_m"], r
    assert r["inspeccion"] == (caso == "nominal"), r
    assert r["motivo"] == ("inspeccion_completada" if r["inspeccion"] else "reserva_insuficiente"), r
    r["cota_dosis_Gy"] = {}
    r["tasa_max_Gy_s"] = {}
    r["presupuesto_Gy"] = {}
    r["muestras_respaldo"] = {}
    r["reserva_al_iniciar_regreso_Gy"] = {}
    r["margen_minimo_reserva_Gy"] = {}
    r["utilizacion_tramo_rechazado_046"] = (
        float(ros[retroceso]["utilizacion_proximo_tramo_046"]) if caso == "reserva_baja" else None
    )
    if caso == "reserva_baja":
        assert r["utilizacion_tramo_rechazado_046"] > 1., r
    for nombre in nombres:
        dosis = serie(ros, f"cota_{nombre}_Gy")
        tasa = serie(ros, f"tasa_cota_{nombre}_Gy_s")
        tiempo = np.diff(t, prepend=0)
        previa = np.r_[tasa[0], tasa[:-1]]
        previa_dosis = config["dosis"].get("dosis_previa_Gy", {}).get(nombre, 0.0)
        assert np.allclose(dosis, previa_dosis + np.cumsum(np.maximum(tasa, previa)*tiempo), atol=1e-9), (caso, nombre)
        limite = presupuesto.get(nombre, presupuesto["general"])
        assert 0 <= dosis[-1] < limite, (caso, nombre)
        reserva = serie(ros, f"retorno_{nombre}_Gy")
        incremento_ret = dosis[-1] - dosis[retroceso:-1]
        margen_ret = reserva[retroceso:-1] - incremento_ret
        assert np.all(margen_ret >= -1e-9), (caso, nombre, margen_ret.min())
        r["margen_minimo_reserva_Gy"][nombre] = float(margen_ret.min())
        r["cota_dosis_Gy"][nombre] = float(dosis[-1])
        r["tasa_max_Gy_s"][nombre] = float(tasa.max())
        r["presupuesto_Gy"][nombre] = limite
        r["muestras_respaldo"][nombre] = int(np.count_nonzero(serie(ros, f"soporte_{nombre}") == 1))
        r["reserva_al_iniciar_regreso_Gy"][nombre] = float(ros[retroceso][f"retorno_{nombre}_Gy"])
    r["componente_limitante"] = max(nombres, key=lambda n: r["cota_dosis_Gy"][n]/r["presupuesto_Gy"][n])
    r["margen_final_Gy_camara"] = r["presupuesto_Gy"]["camara"] - r["cota_dosis_Gy"]["camara"]
    r["tiempo_perm_al_regreso_s"] = float(ros[retroceso]["tiempo_restante_s"])
    seleccion = next((linea for linea in ros if linea["modo"] == "avance"
                      and float(linea["v_max_m_s"]) > datos["velocidades_m_s"][0]), None)
    r["primer_crucero_rapido_s"] = float(seleccion["t_s"]) if seleccion else None
    r["tasa_camara_al_acelerar_Gy_s"] = float(seleccion["tasa_cota_camara_Gy_s"]) if seleccion else None
    r["tiempo_perm_al_acelerar_s"] = float(seleccion["tiempo_restante_s"]) if seleccion else None
    return r, ros


def graficar(raiz, resultados, tablas):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.family": "Times New Roman", "font.size": 11,
                         "pdf.fonttype": 42, "axes.spines.top": False,
                         "axes.spines.right": False})
    fig, ejes = plt.subplots(2, 2, figsize=(8, 5.65), constrained_layout=True)
    for caso, titulo, color in zip(CASOS[:2], TITULOS[:2], COLORES, strict=True):
        ros = tablas[caso]
        t = serie(ros, "t_s")
        cambio = resultados[caso]["tiempo_hasta_retorno_s"]
        usa = t <= cambio
        cx, cy = serie(ros, "x_m"), serie(ros, "y_m")
        ejes[0,0].plot(cx[usa], cy[usa], color=color, label=titulo, lw=1.7, alpha=.9)
        ejes[0,0].plot(cx[~usa], cy[~usa], color=color, ls="--", lw=1.05, alpha=.8)
        ejes[0,0].scatter(*resultados[caso]["punto_retorno_m"], color=color, s=32, marker="o", zorder=3)
        ejes[0,1].plot(t, serie(ros,"tasa_cota_dosimetro_Gy_s"), color=color, lw=1.28, label=titulo)
        dosis = serie(ros, "cota_camara_Gy")
        reserva = serie(ros, "retorno_camara_Gy")
        ejes[1,0].plot(t, dosis, color=color, lw=1.5, label=titulo)
        ejes[1,0].plot(t, dosis+reserva, color=color, lw=1.05, linestyle="--")
        ejes[1,0].axhline(resultados[caso]["presupuesto_Gy"]["camara"], color=color, alpha=.6, lw=.75, ls=":")
        ejes[1,1].plot(t, serie(ros, "v_medida_m_s"), color=color, lw=1.3)
        ejes[1,1].step(t, serie(ros, "v_max_m_s"), where="post", color=color, lw=.7, linestyle="--", alpha=.65)
    ejes[0,0].set(title="Trayectoria y comienzo del regreso", xlabel="x [m]", ylabel="y [m]", aspect="equal")
    ejes[0,0].legend(loc="lower right", frameon=False, fontsize=10)
    ejes[0,1].set(title="Dosímetro embarcado", xlabel="Tiempo [s]", ylabel="Tasa [Gy(Si)/s]")
    ejes[1,0].set(title="Dosis de cámara y reserva de regreso", xlabel="Tiempo [s]", ylabel="Dosis [Gy(Si)]")
    ejes[1,1].set(title="Velocidad de traslación", xlabel="Tiempo [s]", ylabel="Velocidad [m/s]")
    for ax in ejes.flat:
        ax.grid(alpha=.23, color="#7f919e")
        ax.set_axisbelow(True)
    fig.savefig(raiz / "autonomia_dosis.pdf")
    plt.close(fig)


def latex(resultados, directorio, raiz):
    def n(valor, dec=2):
        return format(valor, f".{dec}f").replace(".", ",")
    normal, baja, estricta = (resultados[caso] for caso in CASOS)
    filas = []
    for titulo, r in zip(TITULOS[:2], (normal,baja), strict=True):
        filas.append(f"{titulo} & {n(r['distancia_hasta_retorno_m'])} & "
                     f"{n(r['tiempo_s'])} & {n(r['cota_dosis_Gy']['camara'],3)} & "
                     f"{n(r['presupuesto_Gy']['camara'])} " + r"\\")
    texto = r"""
\begin{table}[H]
\centering
\caption{Decisiones del lazo M16 con la misma malla OpenMC.}
\label{tab:resultados-m16}
\begin{tabular}{@{}lrrrr@{}}
\toprule
Ensayo & Ida [m] & Total [s] & Cota cámara [Gy(Si)] & Presupuesto [Gy(Si)] \\
\midrule
""" + "\n".join(filas) + r"""
\bottomrule
\end{tabular}
\end{table}
"""
    texto += (f"El tramo rechazado comprometía el {n(100*baja['utilizacion_tramo_rechazado_046'],1)}"
              r"\% del presupuesto de cámara a 0,46 m/s. "
              f"La retirada empezó a los {n(baja['tiempo_hasta_retorno_s'])} s. "
              f"El error de retorno fue menor que 9 mm en ambos recorridos. Sin respaldo de malla "
              f"se inhibió el avance a los {n(estricta['tiempo_s'])} s. "
              r"Las curvas están en la figura~\ref{fig:autonomia-dosis-m16}." + "\n")
    (directorio / "js6300_m16_resultados.tex").write_text(texto, encoding="utf-8")
    grafica = "../" + raiz.relative_to(directorio.resolve().parents[1]).as_posix() + "/autonomia_dosis.pdf"
    anexo = r"""
\begin{figure}[!htbp]
\centering
\caption{Ensayos M16 en lazo cerrado. En la planta, el punto marca el inicio del retorno
y el trazo discontinuo muestra la retirada. En dosis, la línea continua es la acumulación,
la discontinua suma la reserva de vuelta y la punteada marca el presupuesto.
En velocidad, la línea discontinua es el límite del supervisor de dosis.}
\label{fig:autonomia-dosis-m16}
\includegraphics[width=.94\linewidth]{""" + grafica + r"""}
\end{figure}
"""
    anexo += (f"En el avance nominal se pasó de 0,35 a 0,46 m/s a los "
              f"{n(normal['primer_crucero_rapido_s'],1)} s. La tasa de control de "
              f"cámara era {n(normal['tasa_camara_al_acelerar_Gy_s'],4)} Gy(Si)/s "
              f"y el menor tiempo de permanencia entre los canales era "
              f"{n(normal['tiempo_perm_al_acelerar_s'])} s con la vuelta reservada. "
              "El cálculo de ese indicador usa la tasa local constante.\n")
    nombres = ("dosimetro", "computadora", "convertidor", "lidar", "camara",
               "supervisor", "logica_5V", "adaptador_can", "driver_pinza")
    rotulos = ("Dosímetro", "Computadora", "Convertidor", "LiDAR", "Cámara",
               "Supervisor", "Lógica de 5 V", "Adaptador CAN", "Controlador de pinza")
    anexo += r"""
\begin{table}[H]
\centering
\caption{Tasa pico nominal y dosis de control al regreso por punto de muestreo.
Los presupuestos virtuales se indican entre paréntesis.}
\label{tab:m16-dosis-equipo}
\begin{tabular}{@{}lrrr@{}}
\toprule
Punto & Tasa [Gy(Si)/s] & Nominal [Gy(Si)] & Reserva baja [Gy(Si)] \\
\midrule
"""
    for nombre, rotulo in zip(nombres, rotulos, strict=True):
        anexo += (f"{rotulo} & {n(normal['tasa_max_Gy_s'][nombre],4)} & "
                  f"{n(normal['cota_dosis_Gy'][nombre],3)} ({n(normal['presupuesto_Gy'][nombre],1)}) & "
                  f"{n(baja['cota_dosis_Gy'][nombre],3)} ({n(baja['presupuesto_Gy'][nombre],1)}) "
                  + r"\\" + "\n")
    anexo += r"""
\bottomrule
\end{tabular}
\end{table}
"""
    (directorio / "js6300_m16_anexo.tex").write_text(anexo, encoding="utf-8")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("raiz", type=Path)
    p.add_argument("latex", type=Path)
    a = p.parse_args()
    raiz = a.raiz.resolve()
    repo = Path(__file__).resolve().parents[3]
    cfg = json.loads((raiz / "nominal/parametros.json").read_text())
    dosis = cfg["dosis"]
    modelo = Dosimetro(repo / cfg["campo_openmc"], k_sigma=dosis["k_sigma"],
                      tasa_sin_soporte_Gy_s=dosis["tasa_sin_soporte_Gy_s"])
    resultados, tablas = {}, {}
    for caso in CASOS:
        resultados[caso], tablas[caso] = evaluar_caso(raiz, caso, repo)
    assert resultados["reserva_baja"]["distancia_hasta_retorno_m"] < resultados["nominal"]["distancia_hasta_retorno_m"]
    (raiz / "resultado_m16.json").write_text(
        json.dumps({"campo": modelo.resumen_campo, "casos": resultados},
                   ensure_ascii=False, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    graficar(raiz, resultados, tablas)
    latex(resultados, a.latex, raiz)
