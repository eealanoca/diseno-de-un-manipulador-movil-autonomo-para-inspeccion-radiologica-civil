"""Coteja el cruce Gazebo original, su reproducción y los retornos ROS 2."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m21"))
from nube_bin import leer_paquetes


def tabla(ruta):
    return np.genfromtxt(ruta, names=True, delimiter=",")


def remuestrear(datos, t, campos):
    return np.column_stack([np.interp(t, datos["t_s"], datos[campo]) for campo in campos])


def verificar(caso, carpeta):
    cfg = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    cruce = cfg["m23"]["cruce"]
    original = tabla(caso / cruce["fuente_verdad"])
    repetido = tabla(carpeta / cruce["fuente_verdad"])
    poses = tabla(carpeta / "poses_gazebo.csv")
    campos = ("x_m", "y_m", "z_m")
    campo_pose = (*campos, "roll_rad", "pitch_rad", "yaw_rad")
    t = repetido["t_s"]
    comun = (t >= original["t_s"][0]) & (t <= original["t_s"][-1])
    if not np.any(comun):
        raise ValueError("El cruce original y su reproducción no comparten sellos.")
    error = np.stack([repetido[c][comun] for c in campos], axis=-1)
    error -= remuestrear(original, t[comun], campos)
    error_max = float(np.linalg.norm(error, axis=1).max())
    if error_max > 2.e-3:
        raise ValueError(f"La reproducción difiere de la trayectoria real Gazebo: {error_max:g} m.")

    nx, ny = cfg["haz_horizontal"], cfg["haz_vertical"]
    extr = cfg["extrinseca_xyz_rpy"]
    rot_extr = Rotation.from_euler("xyz", extr[3:])
    mitad = .5 * np.asarray(cruce["dimensiones_m"]) + .015
    ventanas = []
    for sello, buf in leer_paquetes(carpeta / "barridos_ros_xyz.bin", nx, ny):
        t_nube = sello * 1.e-9
        puntos = np.frombuffer(buf, dtype="<f4").reshape(-1, 3)
        puntos = puntos[np.all(np.isfinite(puntos), axis=1)]
        pose = remuestrear(poses, [t_nube], campo_pose)[0]
        centro = remuestrear(repetido, [t_nube], campos)[0]
        en_base = rot_extr.apply(puntos) + extr[:3]
        en_mundo = Rotation.from_euler("xyz", pose[3:]).apply(en_base) + pose[:3]
        coincide = np.all(abs(en_mundo - centro) <= mitad, axis=1) & (en_mundo[:, 2] > .035)
        ventanas.append((t_nube, float(centro[0]), int(coincide.sum())))
    visibles_en_cruce = [
        dato for dato in ventanas
        if cruce["t_inicio_s"] <= dato[0] <= cruce["t_final_s"] and dato[2] >= 4
    ]
    if len(visibles_en_cruce) < 3:
        raise ValueError("No hay retornos suficientes en las posiciones móviles.")
    return dict(
        max_error_verdad_replay_m=error_max, nubes=len(ventanas),
        nubes_con_respaldo=sum(v[2] >= 4 for v in ventanas),
        nubes_con_respaldo_durante_cruce=len(visibles_en_cruce),
        dominio_x_verificado_m=np.array(visibles_en_cruce)[:, 1].take([0, -1]).tolist(),
        criterio_respaldo="Al menos cuatro retornos sobre Z=.035 m dentro de AABB verdad + .015 m.",
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("caso", type=Path)
    cli.add_argument("--nube", type=Path)
    args = cli.parse_args()
    carpeta = args.nube or args.caso / "nube_3d"
    salida = verificar(args.caso, carpeta)
    texto = json.dumps(salida, ensure_ascii=False, indent=2) + "\n"
    (carpeta / "verificacion_cruce.json").write_text(texto, encoding="utf-8")
    print(texto, end="")


if __name__ == "__main__":
    main()
