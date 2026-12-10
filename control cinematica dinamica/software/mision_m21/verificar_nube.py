"""Coteja la adquisición nativa PointCloud2 con las poses y sellos de M20."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from nube_bin import leer_paquetes


MARGEN_S = 1e-8


def leer_barridos(carpeta, ancho, alto):
    sellos = []
    por_capa = np.zeros(alto, dtype=np.int64)
    archivo = carpeta / "barridos_ros_xyz.bin"
    for sello, datos in leer_paquetes(archivo, ancho, alto):
        xyz = np.frombuffer(datos, dtype="<f4").reshape(alto, ancho, 3)
        por_capa += np.isfinite(xyz).all(axis=2).sum(axis=1)
        sellos.append(sello * 1e-9)
    return np.asarray(sellos), por_capa


def firma_obstaculos(sdf):
    mundo = ET.parse(sdf).find("world")
    return {
        modelo.get("name"): (
            modelo.findtext("static"),
            modelo.findtext("pose"),
            tuple(elem.text for elem in modelo.findall(".//geometry/box/size")),
        )
        for modelo in mundo.findall("model")
        if modelo.get("name", "").startswith("m20_obstaculo")
    }


def distancia_sello(sellos, referencias):
    i = np.minimum(np.searchsorted(referencias, sellos), len(referencias) - 1)
    previo = np.maximum(i - 1, 0)
    return np.minimum(np.abs(sellos - referencias[i]), np.abs(sellos - referencias[previo]))


def verificar(carpeta):
    cfg = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    archivo_origen = (carpeta / cfg["mundo_origen"]).resolve()
    assert hashlib.sha256(archivo_origen.read_bytes()).hexdigest() == cfg["sha256_mundo_origen"]
    obstaculos = firma_obstaculos(archivo_origen)
    assert obstaculos and obstaculos == firma_obstaculos(carpeta / "mundo_percepcion.sdf")
    assert list(obstaculos) == cfg["obstaculos_estaticos"]
    ancho, alto = cfg["haz_horizontal"], cfg["haz_vertical"]
    sellos, por_capa = leer_barridos(carpeta, ancho, alto)
    campos = dict(
        linea.split(": ", 1)
        for linea in (carpeta / "formato_ros.txt").read_text(encoding="utf-8").splitlines()
    )
    assert campos["frame_id"] == "lidar_link"
    assert campos["dimensiones"] == f"{ancho} x {alto}"
    assert campos["formato"] == "PointCloud2 (x,y,z FLOAT32)"
    assert int(campos["nubes_recibidas"]) == len(sellos) and np.all(por_capa > 0)
    paso_lidar = 1 / cfg["frecuencia_Hz"]
    esperado = round(cfg["tiempo_final_s"] / paso_lidar)
    assert len(sellos) >= 0.99 * esperado
    assert np.all(np.diff(sellos) > 0) and max(np.diff(sellos)) <= 2 * paso_lidar + MARGEN_S
    assert sellos[0] <= paso_lidar + MARGEN_S
    assert sellos[-1] >= cfg["tiempo_final_s"] - paso_lidar - MARGEN_S

    poses = np.loadtxt(carpeta / "poses_gazebo.csv", delimiter=",", skiprows=1)
    mandadas = np.loadtxt(carpeta / "poses_m14.txt")
    assert np.allclose(np.diff(poses[:, 0]), cfg["dt_s"], rtol=0, atol=MARGEN_S)
    assert sellos[0] >= poses[0, 0] - MARGEN_S and sellos[-1] <= poses[-1, 0] + MARGEN_S
    nubes_pose = np.column_stack([np.interp(sellos, poses[:, 0], poses[:, j]) for j in (1, 2, 3)])
    origen_pose = np.column_stack([np.interp(sellos, mandadas[:, 0], mandadas[:, j]) for j in (1, 2, 3)])
    diferencia = np.linalg.norm(nubes_pose - origen_pose, axis=1)
    desfase_pose = distancia_sello(sellos, poses[:, 0])
    assert max(diferencia) < 1e-6 and max(desfase_pose) <= cfg["dt_s"] / 2 + MARGEN_S

    with (archivo_origen.parent / "capturas/indice.csv").open(encoding="utf-8") as entrada:
        rgb = np.asarray([float(fila["t_frontal_s"]) for fila in csv.DictReader(entrada)])
    rgb = rgb[(rgb >= sellos[0] - MARGEN_S) & (rgb <= sellos[-1] + MARGEN_S)]
    desfase_rgb = distancia_sello(rgb, sellos)
    assert len(rgb) > 0 and max(desfase_rgb) <= paso_lidar + MARGEN_S
    return {
        "caso": cfg["caso"],
        "marco_ros": campos["frame_id"],
        "dimensiones_ros": [ancho, alto],
        "nubes_recibidas": len(sellos),
        "frecuencia_mediana_Hz": float(1 / np.median(np.diff(sellos))),
        "primer_sello_s": float(sellos[0]),
        "ultimo_sello_s": float(sellos[-1]),
        "mayor_intervalo_s": float(max(np.diff(sellos))),
        "retornos_finitos": int(por_capa.sum()),
        "retornos_finitos_por_capa": por_capa.tolist(),
        "desfase_max_captura_pose_s": float(max(desfase_pose)),
        "desviacion_max_pose_reproducida_m": float(max(diferencia)),
        "capturas_rgb_cotejadas": len(rgb),
        "desfase_max_rgb_lidar_s": float(max(desfase_rgb)),
        "obstaculos_conservados": list(obstaculos),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("carpeta", type=Path, help="Carpeta de la adquisición M21.")
    args = parser.parse_args()
    registro = verificar(args.carpeta)
    resumen = json.dumps(registro, ensure_ascii=False, indent=2) + "\n"
    (args.carpeta / "validacion_adquisicion.json").write_text(resumen, encoding="utf-8")
    print(resumen, end="")
