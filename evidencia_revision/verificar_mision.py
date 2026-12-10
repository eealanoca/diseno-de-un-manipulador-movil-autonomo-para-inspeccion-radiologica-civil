"""Coteja los registros incluidos en el ZIP usando solo Python estándar."""

import csv
import json
from collections import Counter
from math import dist, isclose, remainder, sqrt, tau
from pathlib import Path


DIRECTORIO = Path(__file__).resolve().parent


def leer_csv(archivo):
    with archivo.open(encoding="utf-8", newline="") as entrada:
        return list(csv.DictReader(entrada))


def valores(fila, *campos):
    return [float(fila[campo]) for campo in campos]


def comprobar(condicion, caso, criterio):
    if not condicion:
        raise ValueError(f"{caso}: {criterio}")


def cotejar(caso, total):
    carpeta = DIRECTORIO / "mision" / caso
    ajustes = json.loads((carpeta / "ajustes.json").read_text())
    resumen = json.loads((carpeta / "resumen.json").read_text())
    ros = leer_csv(carpeta / "supervisor.csv")
    gazebo = leer_csv(carpeta / "gazebo.csv")
    simulink = leer_csv(carpeta / "simulink.csv")
    brazo = leer_csv(carpeta / "articulaciones.csv")
    acuses = [json.loads(linea) for linea in (carpeta / "acuses.jsonl").read_text().splitlines()]
    ventana = [r for r in ros if r["fase"] == "4"]
    canales = [k.removeprefix("cota_").removesuffix("_Gy")
               for k in ros[0] if k.startswith("cota_")]
    comprobar(len(ros) == len(gazebo) == len(simulink) == total, caso, "ciclos de base")
    comprobar(len(ventana) == len(acuses) == 118 and len(brazo) == 1176, caso, "ventana y estados de brazo")
    errores_base = [0.0, 0.0]
    for r, g, s in zip(ros, gazebo, simulink, strict=True):
        referencia = valores(r, "t_s", "v_m_s", "w_rad_s")
        externas = (valores(g, "t_s", "v_m_s", "w_rad_s"),
                    valores(s, "t_s", "v_aplicada_m_s", "w_aplicada_rad_s"))
        comprobar(all(abs(a-b) <= 1e-9 for e in externas for a, b in zip(e, referencia)),
                  caso, "sello y orden aplicada")
        medida = valores(r, "v_medida_m_s", "w_medida_rad_s")
        for eje, actual in enumerate(medida):
            errores_base[eje] += (actual-referencia[eje+1]) ** 2
        if r["fase"] == "4":
            comprobar(max(map(abs, referencia[1:])) <= 1e-10, caso, "tracción inhibida")
            comprobar(abs(medida[0]) <= .018 and abs(medida[1]) <= .04, caso, "velocidad en maniobra")
    for r, acuse in zip(ventana, acuses, strict=True):
        j = brazo[acuse["paso"] - 1]
        t = float(r["t_s"])
        comprobar(abs(t-acuse["t_supervisor_s"]) <= 1e-9 and not acuse["proteccion"]
                  and 0 <= acuse["sello_ros_ns"] * 1e-9-t < .201, caso, "reloj del acuse")
        for prefijo, sufijo, clave in (("q", "_rad", "q_rad"), ("qd", "_rad_s", "qd_rad_s")):
            estados = [float(j[f"{prefijo}{i}{sufijo}"]) for i in range(1, 7)]
            comprobar(all(abs(a-b) <= 1e-9 for a, b in zip(estados, acuse[clave])),
                      caso, "estado articular del acuse")
    for n, j in enumerate(brazo, start=1):
        comprobar(int(j["paso"]) == n and abs(float(j["t_s"]) - (n-1)*ajustes["periodo_brazo_s"]) <= 1e-9,
                  caso, "índice y sello articular")
        if n > 1:
            comprobar(all(abs(float(j[f"q_activa{i}_rad"]) - float(brazo[n-2][f"q_ref{i}_rad"])) <= 1e-11
                          for i in range(1, 7)), caso, "retardo de un paso")
    cambios_pinza = [float(j["t_s"]) for previo, j in zip(brazo, brazo[1:]) if previo["pinza"] != j["pinza"]]
    comprobar(cambios_pinza == [9.08, 17.34], caso, "cierre y apertura de pinza")
    error_dosis = 0.0
    final = {}
    soportes = {}
    admisibles = {}
    for canal in canales:
        tasa = f"tasa_{canal}_Gy_s"
        acumulada = f"cota_{canal}_Gy"
        d, t_prev, r_prev = 0.0, 0.0, float(ros[0][tasa])
        for fila in ros:
            t, r, guardada = valores(fila, "t_s", tasa, acumulada)
            d += (t-t_prev)*max(r_prev, r)
            error_dosis = max(error_dosis, abs(d-guardada))
            t_prev, r_prev = t, r
        final[canal] = d
        soportes[canal] = Counter(row[f"soporte_{canal}"] for row in ros)
        presupuesto = ajustes["dosis"]["presupuesto_Gy"]
        b = presupuesto.get(canal, presupuesto["general"])
        inicio, reserva, rapidez_dosis = valores(ventana[0], acumulada, f"retorno_{canal}_Gy", tasa)
        admisibles[canal] = (b-inicio-reserva)/rapidez_dosis
    comprobar(error_dosis <= 1e-12, caso, "reintegración de los nueve canales")
    comprobar(min(admisibles, key=admisibles.__getitem__) == "camara"
              and min(admisibles.values()) >= ajustes["horizonte_s"], caso, "canal que limita el permiso")
    t, x, y, psi = valores(ventana[0], "t_s", "x_m", "y_m", "yaw_rad")
    ref = ajustes["pose_acople_m_rad"]
    posicion_acople = dist((x, y), ref[:2])
    guiñada_acople = abs(remainder(psi-ref[3], tau))
    comprobar(posicion_acople <= .03 and guiñada_acople <= .04, caso, "pose de acople")
    retorno = dist(valores(ros[-1], "x_m", "y_m"), ajustes["pose_retorno_m_rad"][:2])
    comprobar(retorno <= ajustes["dosis"]["tolerancia_base_m"] and ros[-1]["fase"] == "8",
              caso, "criterio de retorno")
    error_estiba = max(abs(float(brazo[-1][f"q{i}_rad"])-q) for i, q in enumerate(ajustes["estiba_rad"], 1))
    comprobar(error_estiba <= .035 and brazo[-1]["pinza"] == "0"
              and max(abs(float(brazo[-1][f"qd{i}_rad_s"])) for i in range(1, 7)) <= .06,
              caso, "estiba y pinza terminales")
    for calculado, registrado in (
        (error_estiba, resumen["estiba_error_max_rad"]),
        (retorno, resumen["error_retorno_m"]),
        (final["camara"], resumen["cota_camara_final_Gy"]),
        (admisibles["camara"], resumen["tiempo_dosis_al_inicio_s"]),
        *zip((sqrt(s/total) for s in errores_base), resumen["error_traccion_rms"]),
    ):
        comprobar(isclose(calculado, registrado, abs_tol=1e-10, rel_tol=0), caso, "métrica reproducida")
    print(f"{caso}: {total*len(canales)} acumulados, discrepancia máxima {error_dosis:.3g} Gy(Si)")
    print(f"  Cámara: {final['camara']:.6f} Gy(Si), {admisibles['camara']:.6f} s al autorizar,"
          f" soporte {dict(sorted(soportes['camara'].items()))}")
    print(f"  Retorno: {retorno*1000:.6f} mm. Primer permiso: {t:.2f} s.")


if __name__ == "__main__":
    cotejar("estacion", 202)
    cotejar("ruta", 774)
