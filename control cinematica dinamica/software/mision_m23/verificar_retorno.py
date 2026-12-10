"""Comprueba la selección local, la holgura y la dosis del regreso M25."""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np

from verificar import TOL_SELLO, pruebas_rutas, tabla
from verificar_mision import auditar_capturas, columnas, verificar_mision


MOVIMIENTOS_POR_REGIMEN = {
    "seguimiento": {"avance"}, "orientacion": {"giro"},
    "acople": {"avance", "giro", "reversa"}, "espera": {"paro"},
}
TOL_ORDEN = 1.e-7
TOL_MOVIMIENTO = 1.e-8
TOL_DOSIS_GY = 1.e-12


def par(datos):
    orden = np.asarray(datos, dtype=float)
    if orden.shape != (2,) or not np.isfinite(orden).all():
        raise ValueError("Se esperaba una orden finita con dos componentes (v, ω).")
    return orden


def tipo_movimiento(orden):
    v, w = orden
    if np.hypot(v, w) < TOL_MOVIMIENTO:
        return "paro"
    if abs(v) < TOL_MOVIMIENTO:
        return "giro"
    return "avance" if v > 0. else "reversa"


def iguales(a, b):
    return np.allclose(a, b, atol=TOL_ORDEN, rtol=0)


def verificar_eleccion(fila):
    candidatos = fila.get("candidatos", ())
    if len(candidatos) < 2:
        raise ValueError(f"Faltan alternativas de regreso a t={fila['t_s']:.2f} s.")
    regimen = fila.get("regimen_retorno")
    if regimen not in MOVIMIENTOS_POR_REGIMEN:
        raise ValueError(f"Régimen de regreso desconocido: {regimen!r}.")
    aplicada = par(fila["aplicada"])
    nominal = par(fila["referencia_retorno"])
    ordenes = np.array([par((c["v_m_s"], c["w_rad_s"])) for c in candidatos])
    if len(np.unique(ordenes, axis=0)) != len(ordenes):
        raise ValueError(f"Hay candidatos duplicados a t={fila['t_s']:.2f} s.")
    if not any(iguales(orden, nominal) for orden in ordenes):
        raise ValueError(f"Falta la orden de seguimiento entre las alternativas a t={fila['t_s']:.2f} s.")
    if not np.isfinite([c["peso"] for c in candidatos]).all():
        raise ValueError(f"Hay pesos no finitos a t={fila['t_s']:.2f} s.")
    movimiento = tipo_movimiento(aplicada)
    if movimiento not in MOVIMIENTOS_POR_REGIMEN[regimen]:
        raise ValueError(f"Movimiento incompatible con {regimen} a t={fila['t_s']:.2f} s.")

    contingencia = fila.get("paro_contingencia")
    if not isinstance(contingencia, bool):
        raise ValueError(f"Falta el estado de contingencia a t={fila['t_s']:.2f} s.")
    seleccionadas = [i for i, c in enumerate(candidatos) if c["seleccionada"]]
    if contingencia:
        if seleccionadas or fila.get("seleccion") is not None or movimiento != "paro":
            raise ValueError(f"Parada de contingencia incoherente a t={fila['t_s']:.2f} s.")
        if any(c["admisible"] for c in candidatos):
            raise ValueError("Se activó una contingencia con alternativas admisibles.")
        return regimen, movimiento, None

    if len(seleccionadas) != 1:
        raise ValueError(f"Falta una selección única a t={fila['t_s']:.2f} s.")
    indice = seleccionadas[0]
    candidata = candidatos[indice]
    if not candidata["admisible"] or not iguales(ordenes[indice], par(fila["seleccion"])):
        raise ValueError(f"La orden registrada difiere del candidato admisible a t={fila['t_s']:.2f} s.")
    if not iguales(ordenes[indice], aplicada):
        raise ValueError(f"La orden aplicada difiere del candidato elegido a t={fila['t_s']:.2f} s.")
    return regimen, movimiento, {
        "peso": candidata["peso"],
        "admisibles": sum(c["admisible"] for c in candidatos),
        "cambia_referencia": not iguales(nominal, aplicada),
    }


def verificar_retorno(carpeta):
    config = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    decisiones = [json.loads(linea) for linea in (carpeta / "decision_m23.jsonl").read_text(
        encoding="utf-8").splitlines() if linea.strip()]
    retorno = [d for d in decisiones if d["fase"] == 5]
    if not retorno:
        raise ValueError("No se registraron órdenes de regreso en fase 5.")
    if not any(d.get("candidatos") for d in retorno):
        raise ValueError("El regreso de fase 5 no registró preferencias locales.")

    base = verificar_mision(carpeta)
    if base["fase_terminal"] != 8 or base["error_final_base_m"] > config["dosis"]["tolerancia_base_m"]:
        raise ValueError("No se completó el acople a la base dentro de la tolerancia configurada.")
    if not base["inspeccion_confirmada"]:
        raise ValueError("La misión nominal no confirmó la inspección del bastidor.")
    if base["holgura_min_retorno_m"] is None:
        raise ValueError("La caja no tiene una trayectoria registrada durante el regreso.")
    if min(base["holgura_min_ida_m"], base["holgura_min_retorno_m"]) <= 0:
        raise ValueError("El disco circunscrito de AETHER interseca la caja durante la misión.")

    planta = tabla(carpeta / "lazo_gazebo.csv")
    regreso = planta["fase"] == 5
    np.testing.assert_allclose([d["t_s"] for d in retorno], planta["t_s"][regreso],
                               atol=TOL_SELLO, rtol=0.)
    with (carpeta / "registro_ros_m17.csv").open(encoding="utf-8", newline="") as archivo:
        ros = list(csv.DictReader(archivo))
    previstos = columnas(ros, "utilizacion_prevista")[regreso]
    if not np.isfinite(previstos).all() or float(previstos.max()) > 1. + TOL_ORDEN:
        raise ValueError("Una consigna de regreso carece de presupuesto de dosis suficiente.")
    for canal, limite in base["presupuestos_Gy"].items():
        dosis = columnas(ros, f"cota_{canal}_Gy")
        if (not np.isfinite(dosis).all() or dosis.min() < 0. or dosis.max() > limite + TOL_DOSIS_GY
                or np.any(np.diff(dosis) < -TOL_DOSIS_GY)):
            raise ValueError(f"Dosis no acumulativa o fuera de límite para {canal}.")

    regimenes, movimientos, elegidas = Counter(), Counter(), []
    for fila in retorno:
        regimen, movimiento, datos = verificar_eleccion(fila)
        regimenes[regimen] += 1
        movimientos[movimiento] += 1
        if datos is not None:
            elegidas.append(datos)
    if not pruebas_rutas(retorno):
        raise ValueError("Ningún ciclo de regreso produjo preferencias normalizadas.")

    pesos = np.array([e["peso"] for e in elegidas])
    return {
        **base,
        "ciclos_retorno": len(retorno),
        "ciclos_con_preferencias_retorno": len(elegidas),
        "ciclos_con_contingencia_retorno": len(retorno) - len(elegidas),
        "regimenes_retorno": {k: regimenes[k] for k in sorted(MOVIMIENTOS_POR_REGIMEN)},
        "movimientos_retorno": {k: movimientos[k] for k in ("avance", "giro", "reversa", "paro")},
        "admisibles_por_ciclo_min": min(e["admisibles"] for e in elegidas),
        "admisibles_por_ciclo_max": max(e["admisibles"] for e in elegidas),
        "ciclos_con_orden_distinta_a_referencia": sum(e["cambia_referencia"] for e in elegidas),
        "peso_elegido_min": float(pesos.min()),
        "peso_elegido_max": float(pesos.max()),
        "peso_elegido_mediana": float(np.median(pesos)),
        "utilizacion_prevista_max_retorno": float(previstos.max()),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("caso", type=Path)
    parser.add_argument("--nube", action="store_true", help="Coteja las capturas RGB y las nubes LiDAR.")
    args = parser.parse_args()
    salida = verificar_retorno(args.caso)
    if args.nube:
        salida["capturas"] = auditar_capturas(args.caso)
    texto = json.dumps(salida, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    (args.caso / "verificacion_retorno.json").write_text(texto, encoding="utf-8")
    print(texto, end="")
