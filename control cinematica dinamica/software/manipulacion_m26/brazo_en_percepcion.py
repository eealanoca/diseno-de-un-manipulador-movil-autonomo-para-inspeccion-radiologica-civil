"""Añade las poses prescritas del brazo al mundo de adquisición RGB y LiDAR."""

import argparse
import json
from pathlib import Path
import warnings
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from escena_brazo import EscenaBrazo
from preparar_percepcion import serie
from video_brazo import cargar_brazo


ESLABONES = ("giro", "hombro", "codo", "rollo", "inclinacion", "brida")


def articulaciones(urdf, brazo, directorio):
    archivo_sdf = directorio / "mundo_percepcion.sdf"
    arbol = ET.parse(archivo_sdf)
    mundo = arbol.find("world")
    base = mundo.find("model[@name='aether']/link[@name='base_link']")
    cfg = json.loads((directorio / "parametros.json").read_text(encoding="utf-8"))
    if cfg["escena_manipulacion"].get("eslabones"):
        raise ValueError("El mundo de adquisición ya contiene el brazo articulado.")
    descripcion, filas, tiempos, _ = cargar_brazo(brazo)
    escena = EscenaBrazo(urdf, descripcion, filas[0], filas[-1])
    t = np.arange(0., cfg["tiempo_final_s"] + cfg["dt_s"], cfg["dt_s"])
    poses_base = np.loadtxt(directorio / "poses_m14.txt")
    origen = cfg["escena_manipulacion"]["inicio_traza_mision_s"] - cfg["t_origen_s"]
    campos_q = [f"q{i}_rad" for i in range(1, 7)]
    q = [np.interp(t - origen, tiempos, [fila[k] for fila in filas]) for k in campos_q]
    xyz_rpy = [np.interp(t, poses_base[:, 0], eje) for eje in poses_base[:, 1:].T]
    estados = np.column_stack((*xyz_rpy, *q))
    campos = ("x_base_m", "y_base_m", "z_base_m", "roll_base_rad", "pitch_base_rad", "yaw_base_rad", *campos_q)
    poses = [escena.poses(dict(zip(campos, estado, strict=True))) for estado in estados]
    modelo_urdf = ET.parse(urdf).getroot()
    nombres = []
    with (directorio / "trazas_escena.txt").open("a", encoding="utf-8") as archivo:
        for k in ESLABONES:
            visuales = modelo_urdf.findall(f"link[@name='{k}']/visual")
            if not visuales:
                raise ValueError(f"Faltan visuales URDF del eslabón {k}.")
            nombre = f"brazo_replay_{k}"
            nombres.append(nombre)
            parte = ET.SubElement(mundo, "model", name=nombre)
            ET.SubElement(parte, "static").text = "true"
            matrices = np.array([p[k] for p in poses])
            with warnings.catch_warnings():
                # La orientación se conserva en forma de cuaternión durante el replay.
                warnings.filterwarnings("ignore", message="Gimbal lock detected")
                angulos = Rotation.from_matrix(matrices[:, :3, :3]).as_euler("xyz")
            trayectoria = np.column_stack((matrices[:, :3, 3], angulos))
            ET.SubElement(parte, "pose").text = serie(trayectoria[0])
            ligadura = ET.SubElement(parte, "link", name=k)
            for i, urdf_visual in enumerate(visuales):
                visual = base.find(f"visual[@name='{k}_{i}']")
                if visual is None:
                    raise ValueError(f"Falta la malla SDF de {k}_{i}.")
                base.remove(visual)
                ligadura.append(visual)
                local = urdf_visual.find("origin")
                xyz = "0 0 0" if local is None else local.get("xyz", "0 0 0")
                rpy = "0 0 0" if local is None else local.get("rpy", "0 0 0")
                visual.find("pose").text = f"{xyz} {rpy}"
            for instante, fila in zip(t, trayectoria, strict=True):
                archivo.write(f"{instante:.12g} {nombre} {serie(fila)}\n")
    cfg["escena_manipulacion"]["eslabones"] = nombres
    (directorio / "parametros.json").write_text(json.dumps(cfg, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    ET.indent(arbol)
    arbol.write(archivo_sdf, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("urdf", type=Path)
    cli.add_argument("brazo", type=Path)
    cli.add_argument("directorio", type=Path)
    args = cli.parse_args()
    articulaciones(args.urdf, args.brazo, args.directorio)
