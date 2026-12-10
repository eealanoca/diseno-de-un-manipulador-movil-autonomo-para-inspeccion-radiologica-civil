"""Coteja las trazas nativas del control de tracción y del brazo en línea."""

from argparse import ArgumentParser
import csv
import json
from pathlib import Path

import numpy as np

from coordinar_mision import VELOCIDAD_BASE_M_S, VELOCIDAD_BASE_RAD_S
from planificador_brazo import (
    ACCIONES, ACEL_MAX_RAD_S2, FASES, PlanificadorBrazo, VEL_OBJETIVO_RAD_S, herramienta_dh,
)


def leer_json(archivo):
    return json.loads(archivo.read_text(encoding="utf-8"))


def leer_csv(archivo):
    with archivo.open(encoding="utf-8", newline="") as fuente:
        return list(csv.DictReader(fuente))


def leer_jsonl(archivo):
    return [json.loads(fila) for fila in archivo.read_text(encoding="utf-8").splitlines()]


def columnas(filas, nombres):
    return np.array([[float(r[k]) for k in nombres] for r in filas])


def seis(filas, patron):
    return columnas(filas, [patron.format(j) for j in range(1, 7)])


def verificar(caso):
    brazo = caso / "brazo_en_linea"
    supervisor = leer_json(caso / "resumen_control_integrado.json")
    planta = leer_json(brazo / "resultado_brazo_integrado.json")
    politica = leer_json(brazo / "resultado_planificador_brazo.json")
    ros = leer_csv(caso / "registro_ros_m17.csv")
    gazebo = leer_csv(caso / "lazo_gazebo.csv")
    actuacion = leer_csv(caso / "simulink_lazo/actuacion_simulink.csv")
    juntas = leer_csv(brazo / "trafico_brazo.csv")
    acuses = leer_jsonl(brazo / "acuses_ros.jsonl")
    decisiones = leer_jsonl(brazo / "decisiones_en_linea.jsonl")
    assert supervisor["estado"] == "completada" and supervisor["estiba_acusada"]
    assert planta["terminado"] and not planta["proteccion"]
    assert politica["terminado"] and not politica["proteccion"] and politica["pinza"] == 0
    assert len(decisiones) == politica["decisiones"] > 0
    assert int(float(ros[-1]["fase"])) == 8
    assert all(len(f) == len(ros) for f in (gazebo, actuacion))
    sellos = columnas(ros, ("t_s",))[:, 0]
    orden = columnas(ros, ("v_m_s", "w_rad_s"))
    np.testing.assert_allclose(columnas(gazebo, ("t_s",))[:, 0], sellos, atol=1e-9, rtol=0)
    np.testing.assert_allclose(columnas(actuacion, ("t_s",))[:, 0], sellos, atol=1e-9, rtol=0)
    np.testing.assert_allclose(columnas(actuacion, ("v_aplicada_m_s", "w_aplicada_rad_s")), orden, atol=1e-9, rtol=0)
    np.testing.assert_allclose(columnas(gazebo, ("v_m_s", "w_rad_s")), orden, atol=1e-9, rtol=0)
    fase = columnas(ros, ("fase",))[:, 0].astype(int)
    ventana = fase == 4
    assert len(acuses) == ventana.sum() == supervisor["ciclos_brazo"]
    np.testing.assert_allclose(orden[ventana], 0, atol=1e-10)
    assert np.any(np.linalg.norm(orden[fase == 5], axis=1) > .05)
    configuracion = leer_json(caso / "parametros.json")
    presupuesto = configuracion["dosis"]["presupuesto_Gy"]["camara"]
    cota_camara = columnas(ros, ("cota_camara_Gy",))[:, 0]
    assert np.all(np.diff(cota_camara) >= -1e-10) and cota_camara.max() <= presupuesto
    base_medida = columnas(ros, ("v_medida_m_s", "w_medida_rad_s"))
    assert np.all(np.abs(base_medida[ventana]) <= (VELOCIDAD_BASE_M_S, VELOCIDAD_BASE_RAD_S))
    recorrido = configuracion["control_integrado"]["alcance_recorrido"]
    decisiones_base = leer_jsonl(caso / "decision_m23.jsonl")
    np.testing.assert_allclose([r["t_s"] for r in decisiones_base], sellos, atol=1e-9, rtol=0)
    espera = np.array([r["modo"] == "espera" for r in decisiones_base])
    desvio = np.array([r["modo"] == "desvio" for r in decisiones_base])
    if recorrido == "completo":
        assert np.any(espera) and np.any(desvio)
        np.testing.assert_allclose(orden[espera], 0, atol=1e-10)
        for r, intervencion in zip(decisiones_base, espera | desvio, strict=True):
            if intervencion:
                assert r["caja"] and r["fase"] == 1
                assert r["seleccion"] == r["aplicada"]
    assert len(juntas) == planta["referencias_recibidas"]
    pasos = columnas(juntas, ("paso", "t_s"))
    np.testing.assert_array_equal(pasos[:, 0], np.arange(len(juntas)) + 1)
    np.testing.assert_allclose(pasos[:, 1], np.arange(len(juntas)) * planta["periodo_s"], atol=1e-9, rtol=0)
    q = seis(juntas, "q{}_rad")
    qd = seis(juntas, "qd{}_rad_s")
    ref = seis(juntas, "q_activa{}_rad")
    pares = seis(juntas, "tau{}_Nm")
    ref_nueva = seis(juntas, "q_ref{}_rad")
    qd_nueva = seis(juntas, "qd_ref{}_rad_s")
    qdd_nueva = seis(juntas, "qdd_ref{}_rad_s2")
    np.testing.assert_allclose(ref[1:], ref_nueva[:-1], atol=1e-11, rtol=0)
    assert np.max(np.abs(qd_nueva)) <= VEL_OBJETIVO_RAD_S + 1e-10
    assert np.all(np.max(np.abs(qdd_nueva), axis=0) <= ACEL_MAX_RAD_S2 + 1e-10)
    for t, acuse in zip(sellos[ventana], acuses, strict=True):
        i = acuse["paso"] - 1
        assert abs(t - acuse["t_supervisor_s"]) <= 1e-9 and not acuse["proteccion"]
        assert 0 <= acuse["sello_ros_ns"] * 1e-9 - t < .201
        np.testing.assert_allclose(q[i], acuse["q_rad"], atol=1e-9, rtol=0)
        np.testing.assert_allclose(qd[i], acuse["qd_rad_s"], atol=1e-9, rtol=0)
    assert acuses[-1]["terminado"] and acuses[-1]["paso"] == len(juntas)
    pinza = columnas(juntas, ("pinza",))[:, 0].astype(int)
    cambios = np.flatnonzero(np.diff(pinza)) + 1
    np.testing.assert_array_equal(pinza[cambios], [1, 0])
    ref_decision = [r["paso"] for r in decisiones]
    assert min(ref_decision) > 1 and max(ref_decision) < acuses[-1]["paso"]
    np.testing.assert_array_equal(ref_decision, sorted(set(ref_decision)))
    propio = PlanificadorBrazo(brazo / "aether_brazo_m26.urdf", estacion=brazo / "escena.json")
    for r in decisiones:
        i = r["paso"] - 1
        p = herramienta_dh(q[i], propio.datos)[0]
        np.testing.assert_allclose(p, r["tcp_medido_m"], atol=1e-9, rtol=0)
        np.testing.assert_allclose(pasos[i, 1], r["t_s"], atol=1e-9, rtol=0)
        eleccion, valores = propio.politica.elegir(np.asarray(r["hito_m"]) - p,
                                                 FASES.index(r["fase"]), r["mascara"])
        assert ACCIONES[eleccion] == r["accion"]
        np.testing.assert_allclose(valores, r["valores_q"], atol=1e-5, rtol=0)
    error = q - ref
    resultado = {
        "modo_recorrido": recorrido,
        "duracion_total_s": float(sellos[-1]), "inicio_brazo_s": supervisor["inicio_s"],
        "fin_brazo_s": supervisor["fin_s"], "ciclos_base": len(ros),
        "ciclos_orugas_nulas": int(ventana.sum()), "muestras_articulares": len(juntas),
        "confirmaciones_drl": len(decisiones), "tiempos_pinza_s": pasos[cambios, 1].tolist(),
        "ciclos_espera_cruce": int(espera.sum()),
        "ciclos_desvio_cruce": int(desvio.sum()),
        "velocidad_base_abs_max_durante_brazo": np.max(np.abs(base_medida[ventana]), axis=0).tolist(),
        "error_articular_max_rad": np.max(np.abs(error), axis=0).tolist(),
        "error_articular_rms_rad": np.sqrt(np.mean(error ** 2, axis=0)).tolist(),
        "pares_pico_Nm": np.max(np.abs(pares), axis=0).tolist(),
        "estiba_error_max_rad": float(np.max(np.abs(q[-1] - leer_json(brazo / "escena.json")["estiba_rad"]))),
        "estiba_vel_pico_rad_s": float(np.max(np.abs(qd[-1]))),
        "cota_camara_final_Gy": float(cota_camara[-1]),
        "presupuesto_camara_Gy": presupuesto,
        "error_traccion_rms": np.sqrt(np.mean((base_medida - orden) ** 2, axis=0)).tolist(),
        "reserva_camara_al_inicio_Gy": float(ros[np.flatnonzero(ventana)[0]]["retorno_camara_Gy"]),
        "tiempo_dosis_al_inicio_s": float(ros[np.flatnonzero(ventana)[0]]["tiempo_restante_s"]),
        "error_retorno_m": float(np.linalg.norm(
            columnas(ros[-1:], ("x_m", "y_m"))[0]
            - np.asarray(configuracion["puntos"][0][:2]))),
    }
    return resultado


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("caso", type=Path)
    args = cli.parse_args()
    datos = verificar(args.caso)
    texto = json.dumps(datos, ensure_ascii=False, indent=2, allow_nan=False)
    (args.caso / "metricas_control_integrado.json").write_text(texto + "\n", encoding="utf-8")
    print(texto)


if __name__ == "__main__":
    main()
