"""Coteja una misión completa con cruce dinámico y presupuesto de dosis."""

import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np

from verificar import TOL_SELLO, pruebas_rutas, tabla


def auditar_capturas(carpeta):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m21"))
    from nube_bin import leer_paquetes

    nube = carpeta / "nube_3d"
    config = json.loads((nube / "parametros.json").read_text(encoding="utf-8"))
    sellos = np.array([sello for sello, _ in leer_paquetes(nube / "barridos_ros_xyz.bin",
                        config["haz_horizontal"], config["haz_vertical"])]) * 1.e-9
    formato = (nube / "formato_ros.txt").read_text(encoding="utf-8")
    if "frame_id: lidar_link\n" not in formato or f"nubes_recibidas: {len(sellos)}\n" not in formato:
        raise ValueError("El registro de ROS 2 no coincide con la nube recuperada.")
    dt = np.diff(sellos)
    frecuencia = config["frecuencia_Hz"]
    if len(sellos) < 2 or np.any(dt <= 0.) or np.max(dt) > 1.5 / frecuencia:
        raise ValueError("Cadencia de nubes irregular o faltante.")
    with (carpeta / "capturas/indice.csv").open(encoding="utf-8", newline="") as archivo:
        rgb = np.array([float(fila["t_frontal_s"]) for fila in csv.DictReader(archivo)])
    desfases = np.abs(rgb[:, None] - sellos).min(axis=1)
    if not rgb.size or np.max(desfases) > .151:
        raise ValueError("Una captura RGB no tiene nube cercana.")
    return {
        "nubes_ros2": len(sellos), "capturas_rgb": len(rgb), "frecuencia_hz": frecuencia,
        "t_primera_nube_s": float(sellos[0]), "t_ultima_nube_s": float(sellos[-1]),
        "dt_max_nube_s": round(float(dt.max()), 8), "desfase_max_rgb_nube_s": round(float(desfases.max()), 8),
    }


def columnas(filas, campo):
    return np.asarray([float(f[campo]) if f.get(campo) else np.nan for f in filas])


def evento(filas, fila, sello):
    campos = ("x_m", "y_m", "yaw_rad", "indicacion_Sv_h", "t_lectura_s",
              "indicacion_acumulada_parcial_Sv", "cota_camara_Gy", "retorno_camara_Gy",
              "utilizacion_prevista", "factor_campo_m20")
    return {"t_s": float(sello), "modo": filas[fila]["modo"], "motivo": filas[fila]["motivo"],
            **{campo: float(filas[fila][campo]) if filas[fila].get(campo) else None for campo in campos}}


def verificar_mision(carpeta):
    config = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    presupuesto = config["dosis"]["presupuesto_Gy"]
    cruce = config["m23"]["cruce"]
    modelo = tabla(carpeta / "lazo_gazebo.csv")
    caja = tabla(carpeta / cruce["fuente_verdad"])
    acuse = tabla(carpeta / "simulink_lazo/actuacion_simulink.csv")
    with (carpeta / "registro_ros_m17.csv").open(encoding="utf-8", newline="") as archivo:
        ros = list(csv.DictReader(archivo))
    decisiones = [json.loads(l) for l in (carpeta / "decision_m23.jsonl").read_text(
        encoding="utf-8").splitlines() if l.strip()]
    t = modelo["t_s"]
    np.testing.assert_allclose(acuse["t_s"], t, atol=TOL_SELLO, rtol=0)
    np.testing.assert_allclose(columnas(ros, "t_s"), t, atol=TOL_SELLO, rtol=0)
    np.testing.assert_allclose([d["t_s"] for d in decisiones], t, atol=TOL_SELLO, rtol=0)
    mandos = np.column_stack((modelo["v_m_s"], modelo["w_rad_s"]))
    aplicadas = np.column_stack((acuse["v_aplicada_m_s"], acuse["w_aplicada_rad_s"]))
    np.testing.assert_allclose(aplicadas, mandos, atol=TOL_SELLO, rtol=0)
    np.testing.assert_allclose([d["aplicada"] for d in decisiones], mandos, atol=TOL_SELLO, rtol=0)
    np.testing.assert_allclose(np.column_stack((columnas(ros, "v_m_s"), columnas(ros, "w_rad_s"))),
                               mandos, atol=TOL_SELLO, rtol=0)
    if not acuse["fin"][-1] or int(modelo["fase"][-1]) < 8:
        raise ValueError("La misión no registró un acuse terminal.")
    if not pruebas_rutas(decisiones):
        raise ValueError("La misión carece de ciclos con selector dinámico comprobables.")

    marcadores = np.flatnonzero([f["inspeccion_confirmada"].lower() in {"true", "1"} for f in ros])
    retorno = np.flatnonzero([f["modo"] == "retorno" for f in ros])
    primero_retorno = t[retorno[0]] if retorno.size else np.inf
    paso = np.flatnonzero(modelo["y_m"] >= cruce["y_m"])
    if not paso.size:
        raise ValueError("La base no llegó al eje del cruce.")
    en_mision = (caja["t_s"] >= t[0]) & (caja["t_s"] <= t[-1] + TOL_SELLO)
    tj = caja["t_s"][en_mision]
    centro = np.column_stack((caja["x_m"][en_mision], caja["y_m"][en_mision]))
    base = np.column_stack([np.interp(tj, t, modelo[eje]) for eje in ("x_m", "y_m")])
    semiejes = np.asarray(cruce["dimensiones_m"][:2]) / 2.
    radio = config["m20"]["radio_circunscrito_base_m"]
    holgura = np.linalg.norm(np.maximum(np.abs(centro - base) - semiejes, 0.), axis=1) - radio
    holgura_ida = holgura[tj < primero_retorno]
    holgura_regreso = holgura[tj >= primero_retorno]
    if not np.isclose(np.ptp(centro[:, 0]), abs(cruce["x_final_m"] - cruce["x_inicial_m"]), atol=.01):
        raise ValueError("La caja no ejecutó el cruce previsto.")

    acumulada = columnas(ros, "cota_camara_Gy")
    sonda_tasa = columnas(ros, "indicacion_Sv_h")
    acumulada_sonda = columnas(ros, "indicacion_acumulada_parcial_Sv")
    limites = {k.removeprefix("cota_").removesuffix("_Gy"):
               presupuesto.get(k.removeprefix("cota_").removesuffix("_Gy"), presupuesto["general"])
               for k in ros[0] if k.startswith("cota_") and k.endswith("_Gy")}
    if not limites or not np.all(np.isfinite(acumulada)) or np.any(np.diff(acumulada) < -1.e-12):
        raise ValueError("La dosis de cámara no es válida o dejó de ser acumulativa.")
    peor = max(float(np.nanmax(columnas(ros, f"cota_{k}_Gy") / v)) for k, v in limites.items())
    posicion_fin = np.array([modelo["x_m"][-1], modelo["y_m"][-1]])
    inspeccion = evento(ros, marcadores[0], t[marcadores[0]]) if marcadores.size else None
    regreso = evento(ros, retorno[0], t[retorno[0]]) if retorno.size else None
    final = evento(ros, len(t) - 1, t[-1])
    estacion = np.asarray(config["puntos"][0][:2], dtype=float)
    return {
        "caso": carpeta.name, "ciclos": len(t), "inicio_s": float(t[0]), "fin_s": float(t[-1]),
        "t_primer_seguimiento_s": next((d["t_s"] for d in decisiones if d.get("caja")), None),
        "t_cruce_ida_s": float(t[paso[0]]),
        "holgura_min_ida_m": float(holgura_ida.min()),
        "holgura_min_retorno_m": float(holgura_regreso.min()) if holgura_regreso.size else None,
        "inspeccion_confirmada": inspeccion, "inicio_retorno": regreso, "terminal": final,
        "fase_terminal": int(modelo["fase"][-1]),
        "error_final_base_m": float(np.linalg.norm(posicion_fin - estacion)),
        "error_max_orden_simulink": float(np.abs(aplicadas - mandos).max()),
        "presupuestos_Gy": limites, "cota_final_camara_Gy": float(acumulada[-1]),
        "fraccion_maxima_dosis_acumulada": peor,
        "tasa_maxima_dosimetro_Sv_h": float(np.nanmax(sonda_tasa)),
        "dosis_parcial_dosimetro_Sv": float(acumulada_sonda[-1]),
        "t_mayor_lectura_s": float(t[np.nanargmax(sonda_tasa)]),
        "lecturas_perdidas": int((~np.isfinite(sonda_tasa)).sum()),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("caso", type=Path)
    parser.add_argument("--nube", action="store_true", help="Coteja también el archivo ROS de nubes y el índice RGB.")
    args = parser.parse_args()
    salida = verificar_mision(args.caso)
    if args.nube:
        salida.update(capturas=auditar_capturas(args.caso))
    texto = json.dumps(salida, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    (args.caso / "verificacion_mision.json").write_text(texto, encoding="utf-8")
    print(texto, end="")
