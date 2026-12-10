"""Prepara la reproducción de poses para capturar el LiDAR 3D en ROS 2."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


PASO_S = 0.05
FRECUENCIA_HZ = 5
HACES_HORIZONTALES = 151
CAPAS_VERTICALES = 19
ELEVACION_GRADOS = (-35, 40)
RANGO_M = (0.07, 8.0)
TOPICO_M15 = "/aether/m15/scan"


def leer_poses(origen):
    odometria = np.genfromtxt(origen / "lazo_gazebo.csv", delimiter=",", names=True)
    contacto = np.genfromtxt(origen / "contacto_orugas.csv", delimiter=",", names=True)
    if len(odometria) < 2 or len(contacto) != len(odometria):
        raise ValueError("La odometría y el registro de contacto requieren al menos dos poses comunes.")
    np.testing.assert_allclose(odometria["t_s"], contacto["t_s"], rtol=0, atol=1e-9)
    datos = np.column_stack(
        [odometria[k] for k in ("t_s", "x_m", "y_m", "z_m")]
        + [contacto["roll_rad"], contacto["pitch_rad"], np.unwrap(odometria["yaw_rad"])]
    )
    if not np.isfinite(datos).all() or np.any(np.diff(datos[:, 0]) <= 0):
        raise ValueError("Se requieren poses finitas y sellos estrictamente crecientes.")
    return datos


def preparar(origen, destino, horizonte):
    parametros = json.loads((origen / "parametros.json").read_text())
    archivo_mundo = origen / parametros["mundo"]
    arbol = ET.parse(archivo_mundo)
    mundo = arbol.find("world")
    mundo.set("name", "js6300_m21_nube")
    mundo.find("physics/max_step_size").text = str(PASO_S)
    for modelo in mundo.findall("model"):
        if modelo.get("name") in {"perspectiva", "planta"}:
            mundo.remove(modelo)
    mundo.remove(mundo.find("plugin[@name='aether::Lazo']"))
    ET.SubElement(mundo, "plugin", filename="libaether_percepcion.so", name="aether::Percepcion")
    for uri in mundo.iter("uri"):
        uri.text = os.path.relpath((origen / uri.text).resolve(strict=True), destino)

    robot = mundo.find("model[@name='aether']")
    robot.find("static").text = "true"
    enlace = robot.find("link[@name='base_link']")
    enlace.remove(enlace.find("sensor[@name='camera']"))
    lidar = enlace.find("sensor[@name='lidar']")
    lidar.find("topic").text = TOPICO_M15
    lidar.find("update_rate").text = str(FRECUENCIA_HZ)
    ET.SubElement(lidar, "gz_frame_id").text = "lidar_link"
    patron = lidar.find("lidar/scan")
    horizontal = patron.find("horizontal")
    horizontal.find("samples").text = str(HACES_HORIZONTALES)
    vertical = ET.SubElement(patron, "vertical")
    for clave, valor in (
        ("samples", CAPAS_VERTICALES),
        ("resolution", 1),
        ("min_angle", math.radians(ELEVACION_GRADOS[0])),
        ("max_angle", math.radians(ELEVACION_GRADOS[1])),
    ):
        ET.SubElement(vertical, clave).text = str(valor)
    lidar.find("lidar/range/min").text = str(RANGO_M[0])
    lidar.find("lidar/range/max").text = str(RANGO_M[1])

    poses = leer_poses(origen)
    final_s = float(poses[-1, 0])
    if horizonte is not None:
        if not math.isfinite(horizonte) or not poses[0, 0] < horizonte <= final_s:
            raise ValueError("El horizonte debe quedar dentro de la trayectoria de origen.")
        final_s = horizonte
    pasos = math.ceil((final_s + PASO_S) / PASO_S)
    obstaculos = [
        modelo.get("name")
        for modelo in mundo.findall("model")
        if modelo.get("name", "").startswith("m20_obstaculo")
    ]
    destino.mkdir(parents=True, exist_ok=True)
    ET.indent(arbol)
    arbol.write(destino / "mundo_percepcion.sdf", encoding="utf-8", xml_declaration=True)
    # Nombre de entrada del complemento de repetición de poses de M15.
    np.savetxt(destino / "poses_m14.txt", poses, fmt="%.12g")
    datos_reproduccion = {
        "caso": origen.name,
        "poses": "lazo_gazebo.csv y contacto_orugas.csv de la corrida de origen",
        "mundo_origen": os.path.relpath(archivo_mundo, destino),
        "sha256_mundo_origen": hashlib.sha256(archivo_mundo.read_bytes()).hexdigest(),
        "obstaculos_estaticos": obstaculos,
        "extrinseca_xyz_rpy": list(map(float, lidar.findtext("pose").split())),
        "frecuencia_Hz": FRECUENCIA_HZ,
        "haz_horizontal": HACES_HORIZONTALES,
        "haz_vertical": CAPAS_VERTICALES,
        "azimut_deg": [
            round(math.degrees(float(horizontal.findtext(e))), 6)
            for e in ("min_angle", "max_angle")
        ],
        "elevacion_deg": ELEVACION_GRADOS,
        "distancia_m": RANGO_M,
        "tiempo_final_s": final_s,
        "pasos_gazebo": pasos,
        "dt_s": PASO_S,
        "topic_ros": TOPICO_M15 + "/points",
    }
    if "m23" in parametros:
        datos_reproduccion["m23"] = parametros["m23"]
    (destino / "parametros.json").write_text(
        json.dumps(datos_reproduccion, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    return pasos


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("origen", type=Path, help="Carpeta de la corrida M20.")
    parser.add_argument("destino", type=Path, help="Carpeta de adquisición M21.")
    parser.add_argument("--horizonte", type=float, help="Final de un piloto, en segundos.")
    args = parser.parse_args()
    print(preparar(args.origen.resolve(), args.destino.resolve(), args.horizonte))
