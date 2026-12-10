"""Contrasta decisiones M23 con la actuación y la geometría registrada por Gazebo."""

import argparse
import json
from pathlib import Path

import numpy as np


TOL_SELLO = 1.e-7


def tabla(archivo):
    datos = np.genfromtxt(archivo, delimiter=",", names=True)
    if datos.size < 2 or np.any(np.diff(datos["t_s"]) <= 0):
        raise ValueError(f"Traza incompleta o con sellos duplicados en {archivo}.")
    return datos


def diferencia(a, b, campos):
    return max(float(np.max(np.abs(a[k] - b[j]))) for k, j in campos)


def pruebas_rutas(decisiones, temperatura=.35):
    cantidades = []
    for fila in decisiones:
        candidatos = fila.get("candidatos", ())
        if not candidatos:
            continue
        pesos = np.asarray([c["peso"] for c in candidatos])
        habilitados = np.asarray([c["admisible"] for c in candidatos])
        if np.any(pesos < -TOL_SELLO) or np.any(abs(pesos[~habilitados]) > TOL_SELLO):
            raise ValueError("Una maniobra vetada recibió peso o se registró un peso negativo.")
        seleccion = [c for c in candidatos if c.get("seleccionada")]
        if habilitados.any():
            if len(seleccion) != 1 or not np.isclose(pesos.sum(), 1., atol=TOL_SELLO, rtol=0):
                raise ValueError("Normalización o elección local incoherente.")
            if abs(seleccion[0]["peso"] - pesos.max()) > TOL_SELLO:
                raise ValueError("La maniobra elegida no coincide con el máximo del mapa 2D.")
            costos = np.asarray([c["coste"] for c in candidatos])[habilitados]
            esperados = np.exp(-(costos - costos.min()) / temperatura)
            np.testing.assert_allclose(pesos[habilitados], esperados / esperados.sum(), rtol=1.e-7, atol=TOL_SELLO)
            cantidades.append(int(habilitados.sum()))
        elif seleccion or np.any(abs(pesos) > TOL_SELLO):
            raise ValueError("Se puntuó una maniobra cuando todas estaban vetadas.")
    return cantidades


def verificar(carpeta, exigir_lazo=True):
    config = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    cruce = config["m23"]["cruce"]
    robot = tabla(carpeta / "lazo_gazebo.csv")
    verdad = tabla(carpeta / "obstaculo_gazebo.csv")
    decisiones = [json.loads(l) for l in (carpeta / "decision_m23.jsonl").read_text().splitlines() if l.strip()]
    t = robot["t_s"]
    tdec = np.array([f["t_s"] for f in decisiones])
    np.testing.assert_allclose(tdec, t, atol=TOL_SELLO, rtol=0)
    aplicada = np.array([f["aplicada"] for f in decisiones])
    recibida = np.column_stack((robot["v_m_s"], robot["w_rad_s"]))
    np.testing.assert_allclose(aplicada, recibida, atol=TOL_SELLO, rtol=0)
    observadas = [f for f in decisiones if f["seleccion"] is not None]
    if observadas:
        np.testing.assert_allclose([f["seleccion"] for f in observadas],
                                   [f["aplicada"] for f in observadas], atol=TOL_SELLO, rtol=0)
    if not (verdad["t_s"][0] <= t[0] and verdad["t_s"][-1] >= t[-1] - TOL_SELLO):
        raise ValueError("La pose del obstáculo no cubre el ensayo completo.")
    semiejes = np.asarray(cruce["dimensiones_m"][:2]) / 2.
    radio = config["m20"]["radio_circunscrito_base_m"]
    intermedia = (verdad["t_s"] >= t[0]) & (verdad["t_s"] <= t[-1]+TOL_SELLO)
    tv = verdad["t_s"][intermedia]
    centro = np.column_stack((verdad["x_m"][intermedia], verdad["y_m"][intermedia]))
    posicion = np.column_stack([np.interp(tv, t, robot[eje]) for eje in ("x_m", "y_m")])
    holgura = np.linalg.norm(np.maximum(np.abs(centro - posicion) - semiejes, 0.), axis=1) - radio
    j = int(np.argmin(holgura))
    if holgura[j] <= 0.:
        raise ValueError(f"El disco de la base interseca el obstáculo a t={tv[j]:.2f} s.")
    desplazamiento = float(np.ptp(centro[:, 0]))
    esperado = abs(cruce["x_final_m"] - cruce["x_inicial_m"])
    if not np.isclose(desplazamiento, esperado, atol=.01, rtol=0):
        raise ValueError("Gazebo no reprodujo el desplazamiento transversal del obstáculo.")
    if not (np.min(centro[:, 0]) < robot["x_m"][0] < np.max(centro[:, 0])):
        raise ValueError("El obstáculo no cruzó el eje por el que se aproxima la base.")
    seguimiento = [i for i, f in enumerate(decisiones) if f.get("caja") is not None]
    if not seguimiento:
        raise ValueError("El control no registró la detección de un obstáculo.")
    normalizacion = pruebas_rutas(decisiones)
    if not normalizacion:
        raise ValueError("No hay preferencias verificables por ciclo.")

    parada = (np.abs(robot["v_m_s"]) < 1.e-7) & (np.abs(robot["w_rad_s"]) < 1.e-7)
    despues_de_arrancar = np.cumsum(~parada) > 0
    periodos = []
    inicio = None
    for i, quieto in enumerate(parada & despues_de_arrancar):
        if quieto and inicio is None:
            inicio = i
        if not quieto and inicio is not None:
            if any(decisiones[k].get("caja") is not None for k in range(inicio, i)):
                periodos.append(dict(desde_s=float(t[inicio]), reanuda_s=float(t[i]),
                                     duracion_s=round(float(t[i]-t[inicio]), 6), modo=decisiones[inicio]["modo"]))
            inicio = None
    paso = np.flatnonzero(robot["y_m"] >= cruce["y_m"] + semiejes[1] + radio)
    if not len(paso):
        raise ValueError("La base no rebasó la zona de cruce.")
    cruce_eje = int(np.flatnonzero(robot["y_m"] >= cruce["y_m"])[0])
    i0 = max(0, cruce_eje - 1)
    eje_paso = float(np.interp(cruce["y_m"], robot["y_m"][i0:cruce_eje + 1],
                               robot["x_m"][i0:cruce_eje + 1]))
    centro_paso = float(np.interp(t[paso[0]], tv, centro[:, 0]))

    salida = dict(caso=carpeta.name, ciclos=len(t), instante_deteccion_s=float(t[seguimiento[0]]),
                  sello_deteccion_lidar_s=decisiones[seguimiento[0]].get("t_lidar_s"),
                  t_holgura_min_s=float(tv[j]), holgura_min_m=float(holgura[j]),
                  desplazamiento_obstaculo_m=desplazamiento,
                  t_paso_s=float(t[paso[0]]), x_paso_m=eje_paso, x_obstaculo_al_liberar_m=centro_paso,
                  desvio_lateral_m=abs(float(robot["x_m"][0]) - eje_paso),
                  periodos_parada=periodos, modos=sorted({f["modo"] for f in decisiones}),
                  ciclos_preferencia=len(normalizacion), candidatas_admisibles_max=max(normalizacion))
    acuse = carpeta / "simulink_lazo/actuacion_simulink.csv"
    if acuse.is_file():
        simulink = tabla(acuse)
        np.testing.assert_allclose(simulink["t_s"], t, atol=TOL_SELLO, rtol=0)
        error = diferencia(simulink, robot, (("v_aplicada_m_s", "v_m_s"), ("w_aplicada_rad_s", "w_rad_s")))
        if error > TOL_SELLO or not int(simulink["fin"][-1]):
            raise ValueError("La planta y la compuerta Simulink no coinciden.")
        salida.update(ciclos_simulink=len(simulink), error_max_actuacion=error)
    elif exigir_lazo:
        raise ValueError("Falta el acuse de Simulink.")
    return salida


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("casos", nargs="+", type=Path)
    parser.add_argument("--salida", type=Path)
    parser.add_argument("--piloto", action="store_true", help="Admite pruebas de la planta sin acuse Simulink.")
    args = parser.parse_args()
    datos = [verificar(c, not args.piloto) for c in args.casos]
    resultado = json.dumps(datos, ensure_ascii=False, indent=2) + "\n"
    if args.salida is not None:
        args.salida.write_text(resultado, encoding="utf-8")
    print(resultado, end="")
