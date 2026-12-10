"""Coteja retornos LiDAR y proyecciones RGB de los modelos de la estación."""

import argparse
import csv
import itertools
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m21"))
from nube import cargar


CAMPO_PX_MIN = 4
TOLERANCIA_SUPERFICIE_M = .015
RETORNOS_MINIMOS = 3
POSE = ("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad")
SIGNOS_CAJA = np.array(list(itertools.product((-1., 1.), repeat=3)))
ARISTAS_CAJA = [(a, b) for a, b in itertools.combinations(range(8), 2) if (a ^ b).bit_count() == 1]


def datos_caja(modelo):
    piezas = []
    for parte in modelo.findall("link/collision"):
        pose = np.fromstring(parte.findtext("pose", "0 0 0 0 0 0"), sep=" ")
        tamano = np.fromstring(parte.findtext("geometry/box/size"), sep=" ")
        piezas.append((pose[:3], Rotation.from_euler("xyz", pose[3:]), tamano / 2.))
    return piezas


def leer_poses(carpeta, modelos):
    base = np.loadtxt(carpeta / "poses_gazebo.csv", delimiter=",", skiprows=1)
    trazas = {nombre: [] for nombre in modelos}
    with (carpeta / "poses_escena_gazebo.csv").open(encoding="utf-8", newline="") as archivo:
        for fila in csv.DictReader(archivo):
            if fila["modelo"] in trazas:
                trazas[fila["modelo"]].append([float(fila[k]) for k in ("t_s", *POSE)])
    return base, {nombre: np.array(dato) for nombre, dato in trazas.items() if dato}


def interpolar(sellos, trayectoria):
    xyz = trayectoria[:, 1:4]
    angulos = np.unwrap(trayectoria[:, 4:], axis=0)
    coords = np.column_stack((xyz, angulos))
    return np.column_stack([np.interp(sellos, trayectoria[:, 0], valor) for valor in coords.T])


def poses_modelos(sellos, modelos, trazas):
    poses = {}
    for nombre, modelo in modelos.items():
        if nombre in trazas:
            poses[nombre] = interpolar(sellos, trazas[nombre])
        else:
            pose = np.fromstring(modelo.findtext("pose"), sep=" ")
            poses[nombre] = np.broadcast_to(pose, (len(sellos), 6))
    return poses


def cerca_de_superficie(puntos, piezas, tolerancia):
    coincide = np.zeros(len(puntos), dtype=bool)
    for centro, rotacion, semiejes in piezas:
        desvio = abs(rotacion.inv().apply(puntos - centro)) - semiejes
        distancia = np.linalg.norm(np.maximum(desvio, 0.), axis=1) + np.minimum(desvio.max(axis=1), 0.)
        coincide |= abs(distancia) <= tolerancia
    return coincide


def retornos_por_modelo(carpeta, config, base, modelos, cajas, trazas):
    nanosegundos, nubes = cargar(carpeta / "barridos_ros_xyz.bin", config["haz_horizontal"], config["haz_vertical"])
    reloj = nanosegundos / 1.e9
    posiciones = interpolar(reloj, base)
    cuerpos = poses_modelos(reloj, modelos, trazas)
    montaje = np.array(config["extrinseca_xyz_rpy"])
    rotacion_sensor = Rotation.from_euler("xyz", montaje[3:])
    conteos = {nombre: np.zeros(len(nubes), dtype=int) for nombre in modelos}
    for i, nube in enumerate(nubes):
        xyz = nube.reshape(-1, 3)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if not len(xyz):
            continue
        montados = rotacion_sensor.apply(xyz) + montaje[:3]
        mundial = Rotation.from_euler("xyz", posiciones[i, 3:]).apply(montados) + posiciones[i, :3]
        # El pavimento queda fuera del cotejo de las columnas.
        elevados = mundial[mundial[:, 2] > .025]
        if not len(elevados):
            continue
        for nombre, valores in conteos.items():
            pose = cuerpos[nombre][i]
            en_modelo = Rotation.from_euler("xyz", pose[3:]).inv().apply(elevados - pose[:3])
            valores[i] = np.count_nonzero(cerca_de_superficie(en_modelo, cajas[nombre], TOLERANCIA_SUPERFICIE_M))
    return reloj, conteos


def vertices_camara(vertices, plano):
    visibles = vertices[vertices[:, 0] >= plano]
    bordes = []
    for a, b in ARISTAS_CAJA:
        p, q = vertices[[a, b]]
        if (p[0] < plano) != (q[0] < plano):
            bordes.append(p + (q - p) * (plano - p[0]) / (q[0] - p[0]))
    return np.vstack((visibles, bordes)) if bordes else visibles


def proyeccion_rgb(carpeta, config, base, modelos, cajas, trazas):
    with (carpeta / "rgb/indice.csv").open(encoding="utf-8", newline="") as archivo:
        reloj = np.array([float(fila["t_s"]) for fila in csv.DictReader(archivo)])
    camara = config["camara"]
    montaje = np.array(camara["extrinseca_xyz_rpy"])
    pose_base = interpolar(reloj, base)
    rotacion_base = Rotation.from_euler("xyz", pose_base[:, 3:])
    centros = rotacion_base.apply(np.broadcast_to(montaje[:3], (len(reloj), 3))) + pose_base[:, :3]
    extrinseca = rotacion_base * Rotation.from_euler("xyz", montaje[3:])
    ancho, alto = camara["resolucion_px"]
    focal = ancho * .5 / np.tan(camara["fov_horizontal_rad"] / 2.)
    medio = np.array([(ancho - 1) / 2., (alto - 1) / 2.])
    cerca, lejos = camara.get("rango_m", (.075, 22.))
    poses = poses_modelos(reloj, modelos, trazas)
    areas = {nombre: np.zeros(len(reloj), dtype=int) for nombre in modelos}
    for i, (sensor, giro) in enumerate(zip(centros, extrinseca, strict=True)):
        for nombre, partes in cajas.items():
            pose = poses[nombre][i]
            orientacion = Rotation.from_euler("xyz", pose[3:])
            envolventes = []
            for centro, rotacion, semiejes in partes:
                aristas = rotacion.apply(SIGNOS_CAJA * semiejes) + centro
                mundo = orientacion.apply(aristas) + pose[:3]
                vertices = giro.inv().apply(mundo - sensor)
                if vertices[:, 0].min() > lejos:
                    continue
                poligono = vertices_camara(vertices, cerca)
                if len(poligono):
                    uv = medio - focal * poligono[:, 1:] / poligono[:, :1]
                    envolventes.append(uv)
            if envolventes:
                uv = np.vstack(envolventes)
                inferior = np.maximum(uv.min(axis=0), 0.)
                superior = np.minimum(uv.max(axis=0), [ancho - 1, alto - 1])
                areas[nombre][i] = round(float(np.prod(np.maximum(superior - inferior, 0.))))
    return reloj, areas


def resumir(reloj, conteos, config, umbral):
    inicio = config["escena_manipulacion"]["inicio_traza_mision_s"]
    fin = config["escena_manipulacion"]["fin_traza_mision_s"]
    mision = reloj + config["t_origen_s"]
    fases = (("antes", mision < inicio - 1.e-8),
             ("maniobra", (mision >= inicio - 1.e-8) & (mision <= fin + 1.e-8)),
             ("despues", mision > fin + 1.e-8))
    resumen = {}
    for nombre, observaciones in conteos.items():
        resumen[nombre] = {}
        for fase, mascara in fases:
            relojes, valores = mision[mascara], observaciones[mascara]
            if not len(valores):
                continue
            validos = valores >= umbral
            i = valores.argmax()
            resumen[nombre][fase] = {"muestras": len(valores), "muestras_con_evidencia": int(validos.sum()),
                                     "primera_evidencia_mision_s": float(relojes[validos][0]) if validos.any() else None,
                                     "maximo": int(valores[i]), "tiempo_maximo_mision_s": float(relojes[i])}
    return resumen


def verificar(carpeta):
    config = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    estacion = config["escena_manipulacion"]
    mundo = ET.parse(carpeta / "mundo_percepcion.sdf").find("world")
    nombres = (*estacion["soportes"], estacion["cupon"])
    modelos = {nombre: mundo.find(f"model[@name='{nombre}']") for nombre in nombres}
    cajas = {nombre: datos_caja(modelo) for nombre, modelo in modelos.items()}
    base, trazas = leer_poses(carpeta, modelos)
    if estacion["cupon"] not in trazas:
        raise ValueError("Falta la pose del cupón comprobada por Gazebo.")
    t_lidar, retornos = retornos_por_modelo(carpeta, config, base, modelos, cajas, trazas)
    t_rgb, areas = proyeccion_rgb(carpeta, config, base, modelos, cajas, trazas)
    datos = {"lidar": {"tolerancia_superficie_m": TOLERANCIA_SUPERFICIE_M,
                       "retornos_minimos_por_muestra": RETORNOS_MINIMOS, "total_muestras": len(t_lidar),
                       "modelos": resumir(t_lidar, retornos, config, RETORNOS_MINIMOS)},
             "rgb": {"criterio": "Caja proyectada dentro del encuadre, sin resolver oclusión ni color",
                     "area_minima_px2": CAMPO_PX_MIN, "total_muestras": len(t_rgb),
                     "modelos": resumir(t_rgb, areas, config, CAMPO_PX_MIN)}}
    (carpeta / "verificacion_estacion.json").write_text(
        json.dumps(datos, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return datos


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("carpeta", type=Path, help="Carpeta de adquisición Gazebo de la estación.")
    argumento = cli.parse_args()
    print(json.dumps(verificar(argumento.carpeta), indent=2, ensure_ascii=False))
