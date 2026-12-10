"""Valida la sincronización del brazo y el lazo de tracción inmóvil M26."""

import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np

from compuerta_mision import leer_programa


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m23"))
from verificar_retorno import verificar_retorno


def columna(filas, clave):
    return np.array([float(fila[clave]) for fila in filas])


def validar(caso):
    base = verificar_retorno(caso)
    cfg = json.loads((caso / "parametros.json").read_text(encoding="utf-8"))
    periodo = cfg["periodo_control_s"]
    duracion = leer_programa(caso, cfg["manipulacion_m26"], periodo)
    enlace = json.loads((caso / "mision_manipulacion.json").read_text(encoding="utf-8"))
    if enlace["estado"] != "completada":
        raise ValueError("El lazo no completó el intervalo de manipulación.")
    with (caso / "registro_ros_m17.csv").open(newline="", encoding="utf-8") as archivo:
        ros = list(csv.DictReader(archivo))
    fase = columna(ros, "fase")
    i = np.flatnonzero(fase == 4)
    if not len(i) or np.any(np.diff(i) != 1) or fase[i[0] - 1] != 3 or fase[i[-1] + 1] != 5:
        raise ValueError("Se requiere una fase continua de brazo entre inspección y regreso.")
    t = columna(ros, "t_s")
    inicio, fin = t[i[0]], t[i[-1] + 1]
    np.testing.assert_allclose([inicio, fin, fin - inicio],
                               [enlace["inicio_s"], enlace["fin_s"], duracion], atol=1.e-7, rtol=0.)
    np.testing.assert_allclose(np.diff(t[i[0]:i[-1] + 2]), periodo, atol=1.e-7, rtol=0.)
    if not all(ros[k]["modo"] == "manipulacion" and ros[k]["lectura_valida"] == "1" for k in i):
        raise ValueError("Hubo una orden de brazo sin modo o lectura válidos.")
    np.testing.assert_allclose(columna(ros, "v_m_s")[i], 0., atol=1.e-10, rtol=0.)
    np.testing.assert_allclose(columna(ros, "w_rad_s")[i], 0., atol=1.e-10, rtol=0.)
    velocidad = float(np.max(np.abs(columna(ros, "v_medida_m_s")[i])))
    giro = float(np.max(np.abs(columna(ros, "w_medida_rad_s")[i])))
    if velocidad > .018 or giro > .04:
        raise ValueError("La base excedió la tolerancia de inmovilidad durante el brazo.")
    xy = np.column_stack((columna(ros, "x_m")[i], columna(ros, "y_m")[i]))
    dosis = {}
    fracciones = []
    for nombre, limite in base["presupuestos_Gy"].items():
        acumulada = columna(ros, f"cota_{nombre}_Gy")
        reserva = columna(ros, f"retorno_{nombre}_Gy")
        utilizacion = (acumulada[i] + reserva[i]) / limite
        if not np.all(np.isfinite(utilizacion)) or np.any(utilizacion > 1. + 1.e-8):
            raise ValueError(f"La maniobra supera el presupuesto con reserva para {nombre}.")
        fracciones.append(float(utilizacion.max()))
        dosis[nombre] = float(acumulada[i[-1] + 1] - acumulada[i[0]])
    return {**base, "manipulacion": enlace, "ciclos_brazo": int(len(i)),
            "max_desplazamiento_base_m": float(np.linalg.norm(xy - xy[:1], axis=1).max()),
            "max_velocidad_base_m_s": velocidad, "max_giro_base_rad_s": giro,
            "max_fraccion_con_reserva_brazo": max(fracciones),
            "incremento_dosis_brazo_Gy": dosis}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("caso", type=Path)
    caso = parser.parse_args().caso
    resultados = validar(caso)
    texto = json.dumps(resultados, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
    temporal = caso / "verificacion_m26.json.tmp"
    temporal.write_text(texto, encoding="utf-8")
    temporal.replace(caso / "verificacion_m26.json")
    print(texto, end="")
