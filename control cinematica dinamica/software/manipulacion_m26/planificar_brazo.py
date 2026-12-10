#!/usr/bin/env python3
"""Genera una prueba 6R del cupón pasivo en la pose de inspección M25."""

import argparse
from hashlib import sha256
import json
from math import acos, atan2, ceil, hypot, pi
import os
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation

RAIZ = Path(__file__).resolve().parents[3]
ESTUDIOS = RAIZ / "control cinematica dinamica" / "estudios"
ORIGEN = ESTUDIOS / "js6300_m25" / "cruce_cercano"
URDF = ORIGEN / "aether_js6300_m23.urdf"
SALIDA = ESTUDIOS / "js6300_m26" / "brazo"
CAD = RAIZ / "build" / "retencion_r07"
sys.path.insert(0, str(RAIZ))
os.environ.setdefault("AETHER_CONFIG_CAD", str(CAD / "configuracion_cad.json"))
from cad.orugas6r.geometria import CONFIG
from cad.orugas6r.simulacion import herramienta, herramienta_dh

FASES = ["aproximar", "tomar", "levantar", "transferir", "depositar", "retirar", "estibar", "desplegar"]
DIMENSIONES = np.array([.08, .12, .06])
TOMA = np.array([.425, -.105, .515])
ENTREGA = np.array([.490, .140, .515])
ALTURA = .085
DT = .02
TOLERANCIA_ENTREGA_M = .004
VELOCIDAD_OBJETIVO_RAD_S = .39
ESCALA_APROXIMACION = 1.35


def vector(texto):
    return np.fromstring(texto, sep=" ")


def leer_json(ruta):
    return json.loads(ruta.read_text(encoding="utf-8"))


def rpy_vertical(marco):
    return [0., pi / 2., atan2(-marco[0, 1], marco[1, 1])]


def datos_urdf(modelo):
    articulaciones = {j.get("name"): j for j in modelo.findall("joint")}
    juntas = [articulaciones[f"j{i}"] for i in range(1, 7)]
    datos = {"juntas": [{"desplazamiento_m": vector(j.find("origin").get("xyz")),
                        "eje": vector(j.find("axis").get("xyz"))} for j in juntas],
             "tcp_m": vector(articulaciones["fijo_tool0"].find("origin").get("xyz"))[0]}
    limites = np.array([[float(j.find("limit").get(k)) for k in
                        ("lower", "upper", "effort", "velocity")] for j in juntas])
    return datos, limites


def submodelo(modelo, destino):
    """Conserva juntas e inercias del banco y agrega la masa de prueba al TCP."""
    cadenas = {f"j{i}" for i in range(1, 7)} | {"anclaje", "fijo_tool0", "acople_carga"}
    juntas = [j for j in modelo.findall("joint") if j.get("name") in cadenas]
    enlaces = {j.find(k).get("link") for j in juntas for k in ("parent", "child")}
    robot = ET.Element("robot", name="aether_brazo_m26")
    for link in modelo.findall("link"):
        if link.get("name") not in enlaces:
            continue
        reducido = ET.SubElement(robot, "link", name=link.get("name"))
        if link.find("inertial") is not None:
            reducido.append(link.find("inertial"))
    robot.extend(juntas)
    ET.indent(robot)
    ET.ElementTree(robot).write(destino, encoding="utf-8", xml_declaration=True)


def inversa_vertical(punto, datos, limites):
    hombro, separacion, brazo, antebrazo, muneca, brida = [
        j["desplazamiento_m"] for j in datos["juntas"]]
    x, y, z = punto - hombro - separacion
    radio = hypot(x, y)
    alto = z + brida[0] + datos["tcp_m"]
    a, b = brazo[0], antebrazo[0] + muneca[0]
    coseno = (radio**2 + alto**2 - a**2 - b**2) / (2 * a * b)
    if not -1. <= coseno <= 1.:
        raise ValueError("El objetivo está fuera de alcance.")
    q3 = -acos(coseno)
    q2 = atan2(alto, radio) - atan2(b * np.sin(q3), a + b * np.cos(q3))
    q = np.array([atan2(y, x), q2, q3, 0., -pi / 2 - q2 - q3, 0.])
    if np.any(q < limites[:, 0] - 1.e-9) or np.any(q > limites[:, 1] + 1.e-9):
        raise ValueError("Se rebasa un tope de junta.")
    tcp, marco = herramienta_dh(q, datos)
    np.testing.assert_allclose(tcp, punto, atol=1.e-10, rtol=0.)
    np.testing.assert_allclose(marco[:, 0], [0., 0., -1.], atol=1.e-10, rtol=0.)
    return q


def q_convencional(punto, meta, datos, limites):
    # Referencia del banco mecánico mientras se prepara la inferencia.
    malla = np.linspace(punto, meta, ceil(np.linalg.norm(meta - punto) / .020) + 1)
    return np.array([inversa_vertical(p, datos, limites) for p in malla])


def plan_dqn(punto, meta, datos, limites, fase, politica, registros):
    from politica_dqn import ACCIONES, DIRECCIONES, TOLERANCIA_M, proponer

    q = [inversa_vertical(punto, datos, limites)]
    for _ in range(70):
        error = meta - punto
        if np.max(np.abs(error)) < 1.e-9:
            return np.array(q)
        if np.max(np.abs(error)) <= TOLERANCIA_M:
            q.append(inversa_vertical(meta, datos, limites))
            return np.array(q)
        candidatas = []
        permitidas = []
        for accion in range(len(ACCIONES)):
            delta = proponer(error, accion)
            siguiente = punto + delta
            permitida = (np.linalg.norm(meta - siguiente) < np.linalg.norm(error) - 1.e-10
                         and np.dot(delta, DIRECCIONES[accion]) > 0.
                         and (fase not in (1, 2, 4, 5) or accion in (4, 5)))
            if permitida:
                try:
                    solucion = inversa_vertical(siguiente, datos, limites)
                except ValueError:
                    permitida = False
            permitidas.append(bool(permitida))
            candidatas.append((siguiente, solucion) if permitida else None)
        accion, valores = politica.elegir(error, fase, np.asarray(permitidas))
        registros.append({"fase": fase, "accion": int(accion), "q_valor": np.asarray(valores).tolist(),
                          "admisibles": permitidas, "tcp_local_m": punto.tolist(),
                          "meta_local_m": meta.tolist(), "tolerancia_m": TOLERANCIA_M})
        punto, solucion = candidatas[accion]
        q.append(solucion)
    raise ValueError("La política agotó el horizonte de maniobras.")


def interpolar(nodos, escala=1.):
    """Interpola en longitud articular y suaviza los arranques de cada fase."""
    avance = np.r_[0., np.cumsum(np.max(np.abs(np.diff(nodos, axis=0)), axis=1))]
    conserva = np.r_[True, np.diff(avance) > 1.e-10]
    arco = avance[conserva]
    if len(arco) < 2:
        raise ValueError("Se requiere un tramo de longitud articular no nula.")
    spline = PchipInterpolator(arco / arco[-1], nodos[conserva], axis=0)
    u_prueba = np.linspace(0., 1., 1001)
    pup = 10 * u_prueba**3 - 15 * u_prueba**4 + 6 * u_prueba**5
    dpu = 30 * u_prueba**2 - 60 * u_prueba**3 + 30 * u_prueba**4
    pico = np.abs(spline(pup, 1) * dpu[:, None]).max()
    duracion = DT * ceil(escala * max(.45, pico / VELOCIDAD_OBJETIVO_RAD_S) / DT)
    tiempos = np.arange(round(duracion / DT) + 1) * DT
    u = tiempos / duracion
    p = 10 * u**3 - 15 * u**4 + 6 * u**5
    v = (30 * u**2 - 60 * u**3 + 30 * u**4) / duracion
    a = (60 * u - 180 * u**2 + 120 * u**3) / duracion**2
    sellos = duracion * np.interp(avance / arco[-1], pup, u_prueba)
    return tiempos, spline(p), spline(p, 1) * v[:, None], (
        spline(p, 2) * v[:, None] ** 2 + spline(p, 1) * a[:, None]), sellos


def soportes(origen, giro):
    materiales = []
    for nombre, centro in (("toma", TOMA), ("entrega", ENTREGA)):
        tapa = (giro @ centro + origen)[2] - DIMENSIONES[0] / 2.
        posicion = (giro @ centro + origen).tolist()
        posicion[2] = tapa / 2.
        materiales.append({"nombre": nombre, "centro_m": posicion,
                           "dimensiones_m": [.12, .14, tapa],
                           "yaw_rad": float(Rotation.from_matrix(giro).as_euler("xyz")[2])})
    return materiales


def planificar(destino, pesos=None):
    destino.mkdir(parents=True, exist_ok=True)
    modelo = ET.parse(URDF).getroot()
    cfg = leer_json(ORIGEN / "parametros.json")
    inspeccion = leer_json(ORIGEN / "verificacion_retorno.json")["inspeccion_confirmada"]
    lazo = np.genfromtxt(ORIGEN / "lazo_gazebo.csv", names=True, delimiter=",")
    fila = lazo[np.argmin(np.abs(lazo["t_s"] - inspeccion["t_s"]))]
    origen = np.array([fila[f"{eje}_m"] for eje in "xyz"])
    giro = Rotation.from_euler("z", fila["yaw_rad"]).as_matrix()
    datos, limites = datos_urdf(modelo)
    estiba = np.radians(CONFIG["estiba_deg"])
    inicio, matriz_estiba = herramienta_dh(estiba, datos)
    np.testing.assert_allclose(inversa_vertical(inicio, datos, limites), estiba, atol=1.e-7, rtol=0.)
    alto_toma = TOMA + [0., 0., ALTURA]
    alto_entrega = ENTREGA + [0., 0., ALTURA]
    preapuntar = np.array([.36, 0., .52])
    q_previa = inversa_vertical(preapuntar, datos, limites)
    hitos = [preapuntar, alto_toma, TOMA, alto_toma, alto_entrega, ENTREGA, alto_entrega]
    decisiones = []
    politica = None
    if pesos is not None:
        from politica_dqn import PoliticaDQN
        politica = PoliticaDQN(pesos)
    tramos = [(7, np.vstack((estiba, q_previa)))]
    for fase in range(6):
        pri, fin = hitos[fase: fase + 2]
        if politica is not None:
            tramos.append((fase, plan_dqn(pri, fin, datos, limites, fase, politica, decisiones)))
        else:
            tramos.append((fase, q_convencional(pri, fin, datos, limites)))
    tramos.append((6, np.vstack((tramos[-1][1][-1], estiba))))
    datos_t = []
    cronograma = {}
    reloj = 0.
    for indice, (fase, nodos) in enumerate(tramos):
        escala = ESCALA_APROXIMACION if fase == 0 else 1.
        t, q, qd, qdd, sellos = interpolar(nodos, escala)
        if politica is not None and fase < 6:
            del_tramo = [d for d in decisiones if d["fase"] == fase]
            for decision, sello in zip(del_tramo, sellos[:len(del_tramo)], strict=True):
                decision["t_s"] = float(reloj + sello)
        cronograma[FASES[fase]] = [reloj, reloj + t[-1]]
        datos_t.append(np.column_stack((reloj + t, q, qd, qdd, np.full(len(t), fase)))[int(indice > 0):])
        reloj += t[-1]
    valores = np.vstack(datos_t)
    nombres = ["t_s", *(f"q{j}_rad" for j in range(1, 7)), *(f"qd{j}_rad_s" for j in range(1, 7)),
               *(f"qdd{j}_rad_s2" for j in range(1, 7)), "fase"]
    np.savetxt(destino / "referencias_brazo.csv", valores, header=",".join(nombres),
               delimiter=",", comments="", fmt="%.12g")
    submodelo(modelo, destino / "aether_brazo_m26.urdf")
    carga = float(modelo.find("./link[@name='portacarga']/inertial/mass").get("value"))
    escenas = {
        "origen_mundo_m": origen.tolist(), "yaw_base_rad": float(fila["yaw_rad"]),
        "t_inspeccion_m25_s": float(fila["t_s"]), "estiba_rad": estiba.tolist(),
        "carga_movida_kg": carga, "carga_navegacion_kg": cfg["lastre_kg"],
        "carga_en_estiba_xyz_m": (giro @ inicio + origen).tolist(),
        "carga_en_estiba_rpy_rad": rpy_vertical(giro @ matriz_estiba),
        "objeto_dimensiones_m": DIMENSIONES.tolist(), "soportes": soportes(origen, giro),
        "fase_y_tiempos_s": cronograma,
        "puntos_locales_m": [x.tolist() for x in [inicio, *hitos, inicio]],
        "hitos_mundo_m": [(giro @ p + origen).tolist() for p in [inicio, *hitos, inicio]],
        "modo": "DQN" if pesos is not None else "convencional",
        "sha256_urdf_m25": sha256(URDF.read_bytes()).hexdigest(),
        "hash_pesos": sha256(pesos.read_bytes()).hexdigest() if pesos is not None else None,
        "escala_temporal_aproximacion": ESCALA_APROXIMACION,
        "tolerancia_entrega_m": TOLERANCIA_ENTREGA_M,
    }
    (destino / "escena.json").write_text(json.dumps(escenas, ensure_ascii=False, indent=2) + "\n",
                                         encoding="utf-8")
    with (destino / "decisiones_brazo.jsonl").open("w", encoding="utf-8") as archivo:
        for decision in decisiones:
            archivo.write(json.dumps(decision, ensure_ascii=False, allow_nan=False) + "\n")
    print(escenas["modo"], round(reloj, 2), "s", len(decisiones), "decisiones",
          np.abs(valores[:, 7:13]).max(), "rad/s", flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--salida", type=Path, default=SALIDA)
    cli.add_argument("--pesos", type=Path)
    args = cli.parse_args()
    planificar(args.salida, args.pesos)
