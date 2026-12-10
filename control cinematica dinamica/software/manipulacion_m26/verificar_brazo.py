"""Vincula la maniobra DRL de AETHER con lecturas de Simscape y la pose del cupón."""

import argparse
import csv
import json

import numpy as np
from scipy.spatial.transform import Rotation

from planificar_brazo import ALTURA, ENTREGA, FASES, SALIDA, TOMA, URDF, datos_urdf, herramienta, herramienta_dh, leer_json, rpy_vertical, ET


def leer_csv(path):
    return np.genfromtxt(path, names=True, delimiter=",")


def vectores(datos, campos):
    return np.column_stack([datos[campo] for campo in campos])


def construir_traza(salida):
    referencia = leer_csv(salida / "referencias_brazo.csv")
    medido = leer_csv(salida / "multibody_brazo.csv")
    escena = leer_json(salida / "escena.json")
    resultados = leer_json(salida / "multibody_brazo.json")
    np.testing.assert_allclose(referencia["t_s"], medido["t_s"], atol=1.e-8, rtol=0.)
    t = medido["t_s"]
    q = vectores(medido, [f"q{j}_rad" for j in range(1, 7)])
    q_ref = vectores(referencia, [f"q{j}_rad" for j in range(1, 7)])
    vel = vectores(medido, [f"qd{j}_rad_s" for j in range(1, 7)])
    tau = vectores(medido, [f"tau{j}_Nm" for j in range(1, 7)])
    datos, limites = datos_urdf(ET.parse(URDF).getroot())
    tcp, orientacion = zip(*(herramienta_dh(angulos, datos) for angulos in q), strict=True)
    tcp = np.asarray(tcp)
    tcp_ref = np.asarray([herramienta_dh(angulos, datos)[0] for angulos in q_ref])
    tcp_urdf = np.asarray([herramienta(angulos, datos)[0] for angulos in q])
    np.testing.assert_allclose(tcp, tcp_urdf, atol=1.e-10, rtol=0.)
    r = Rotation.from_euler("z", escena["yaw_base_rad"]).as_matrix()
    origen = np.asarray(escena["origen_mundo_m"])
    tcp_world = tcp @ r.T + origen
    marcos = r @ np.asarray(orientacion)
    rpy = np.array([rpy_vertical(marco) for marco in marcos])
    fin = escena["fase_y_tiempos_s"]
    k_toma = np.argmin(abs(t - fin["tomar"][1]))
    k_entrega = np.argmin(abs(t - fin["depositar"][1]))
    a_tol = float(escena["tolerancia_entrega_m"])
    toma = TOMA
    entrega = ENTREGA
    e_toma = float(np.linalg.norm(tcp[k_toma] - toma))
    e_entrega = float(np.linalg.norm(tcp[k_entrega] - entrega))
    assert e_toma < a_tol and e_entrega < a_tol, "La pose medida supera tolerancia en la cuna."
    agarrado = (np.arange(len(t)) >= k_toma) & (np.arange(len(t)) < k_entrega)
    objeto = np.broadcast_to(toma, tcp.shape).copy()
    objeto[agarrado] = tcp[agarrado]
    objeto[k_entrega:] = tcp[k_entrega]
    obj_rpy = rpy.copy()
    obj_rpy[:k_toma] = rpy[k_toma]
    obj_rpy[k_entrega:] = rpy[k_entrega]
    z_lift = float(np.max(objeto[:, 2]) - toma[2])
    np.testing.assert_allclose(objeto[k_entrega:], np.broadcast_to(objeto[k_entrega], objeto[k_entrega:].shape))
    assert z_lift >= ALTURA - a_tol, "La pieza no sobrepasó el plano de transferencia."
    assert np.min(objeto[:, 2]) >= toma[2] - a_tol
    assert np.all(q >= limites[:, 0] - 1.e-5) and np.all(q <= limites[:, 1] + 1.e-5)
    assert np.max(abs(vel) - limites[:, 3]) <= 1.e-5
    assert np.max(abs(tau) - limites[:, 2]) <= 1.e-5
    tol_estiba = .035
    inicial = float(np.max(abs(q[0] - escena["estiba_rad"])))
    final = float(np.max(abs(q[-1] - escena["estiba_rad"])))
    assert inicial < tol_estiba and final < tol_estiba
    objeto_world = objeto @ r.T + origen
    fase = referencia["fase"].astype(int)

    decisiones = [json.loads(linea) for linea in (salida / "decisiones_brazo.jsonl").read_text(
        encoding="utf-8").splitlines()]
    cambios = 0
    for d in decisiones:
        valores = np.asarray(d["q_valor"])
        permitidas = np.asarray(d["admisibles"])
        assert d["accion"] == int(np.argmax(np.where(permitidas, valores, -np.inf)))
        error = np.asarray(d["meta_local_m"]) - d["tcp_local_m"]
        mejora = np.ravel(np.column_stack((error, -error)))
        comparador = int(np.argmax(np.where(permitidas, mejora, -np.inf)))
        cambios += int(comparador != d["accion"])

    campos_fijos = {"x_base_m": origen[0], "y_base_m": origen[1], "z_base_m": origen[2],
                    "yaw_base_rad": escena["yaw_base_rad"]}
    with (salida / "traza_brazo.csv").open("w", encoding="utf-8", newline="") as archivo:
        campos = ["t_s", "fase", "nombre_fase", "agarre", "evento", "accion", *campos_fijos,
                  *(f"{gr}_{eje}_m" for gr in ("tcp", "objeto") for eje in "xyz"),
                  *(f"objeto_{ang}_rad" for ang in ("roll", "pitch", "yaw")),
                  *(f"q{j}_rad" for j in range(1, 7)), *(f"tau{j}_Nm" for j in range(1, 7)),
                  *(f"qval_{j}" for j in range(1, 7))]
        escritor = csv.writer(archivo)
        escritor.writerow(campos)
        firmas = np.array([d["t_s"] for d in decisiones])
        for k, tt in enumerate(t):
            indice = np.searchsorted(firmas, tt, side="right") - 1
            d = decisiones[indice] if indice >= 0 and decisiones[indice]["fase"] == fase[k] else None
            evento = "cierre" if k == k_toma else "apertura" if k == k_entrega else ""
            escritor.writerow([tt, fase[k], FASES[fase[k]], int(agarrado[k]), evento,
                               d["accion"] if d else -1, *campos_fijos.values(), *tcp_world[k], *objeto_world[k],
                               *obj_rpy[k], *q[k], *tau[k], *(d["q_valor"] if d else [""] * 6)])
    resumen = {
        "exito": True, "duracion_s": float(t[-1]), "modo": escena["modo"], "muestras": len(t),
        "carga_kg": escena["carga_movida_kg"], "lastre_navegacion_kg": escena["carga_navegacion_kg"],
        "tolerancia": {"posicion_m": a_tol, "estiba_rad": tol_estiba},
        "estiba_inicial": True, "estiba_final": True, "error_estiba_inicial_max_rad": inicial,
        "error_estiba_final_max_rad": final, "modelo_simscape": resultados["modelo"],
        "version_matlab": resultados["version"],
        "error_q_ref_max_rad": np.max(abs(q_ref-q), axis=0).tolist(),
        "error_tcp_ref_max_m": float(np.max(np.linalg.norm(tcp_ref-tcp, axis=1))),
        "error_agarre_m": e_toma, "error_deposito_m": e_entrega, "elevacion_m": z_lift,
        "desplazamiento_horizontal_m": float(np.linalg.norm((objeto[-1] - objeto[0])[:2])),
        "t_agarre_s": float(t[k_toma]), "t_deposito_s": float(t[k_entrega]),
        "pico_par_Nm": np.max(abs(tau), axis=0).tolist(),
        "limites_par_Nm": limites[:, 2].tolist(),
        "pico_velocidad_rad_s": np.max(abs(vel), axis=0).tolist(),
        "max_relacion_par": float(np.max(abs(tau) / limites[:, 2])),
        "decisiones_dqn": len(decisiones),
        "ciclos_con_alternativas": sum(sum(d["admisibles"]) >= 2 for d in decisiones),
        "cambios_frente_a_mayor_error": cambios,
        "sha256_pesos": escena["hash_pesos"], "sha256_urdf_m25": escena["sha256_urdf_m25"],
        "supuesto_agarre": "Transferencia mediante unión ideal activada al contacto a tolerancia y retirada al depósito.",
        "alcance_dinamica": "Dinámica 6R a base anclada, recorrido prescrito y masa de 2 kg al TCP en toda la prueba.",
    }
    (salida / "resumen_brazo.json").write_text(json.dumps(resumen, ensure_ascii=False, indent=2) + "\n",
                                                encoding="utf-8")
    print(json.dumps(resumen, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--salida", type=type(SALIDA), default=SALIDA)
    construir_traza(cli.parse_args().salida)
