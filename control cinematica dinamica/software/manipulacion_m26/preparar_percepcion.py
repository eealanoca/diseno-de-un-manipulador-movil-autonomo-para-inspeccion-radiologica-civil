"""Prepara la adquisición Gazebo de la estación y el cupón con poses registradas."""

import argparse
from copy import deepcopy
import csv
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m21"))
from preparar_nube import PASO_S, preparar as preparar_nube


CAMARA_TOPICO = "/aether/m15/camera"
CAMARA_RESOLUCION_PX = (640, 384)
COLORES_SOPORTE = {
    "toma": (".30 .45 .57 1", ".43 .58 .68 1"),
    "entrega": (".24 .46 .42 1", ".37 .57 .52 1"),
}
COLOR_ACERO = ".27 .33 .37 1"
NOMBRE_CUPON = "cupon_inspeccion"
COLOR_CUPON = ".95 .58 .12 1"
CLAVES_POSE = [*(f"objeto_{eje}_m" for eje in "xyz"),
               *(f"objeto_{eje}_rad" for eje in ("roll", "pitch", "yaw"))]


def serie(valores):
    return " ".join(f"{valor:.14g}" for valor in valores)


def crear_modelo(mundo, nombre, pose):
    if mundo.find(f"model[@name='{nombre}']") is not None:
        raise ValueError(f"El mundo ya contiene {nombre}.")
    modelo = ET.SubElement(mundo, "model", name=nombre)
    ET.SubElement(modelo, "static").text = "true"
    ET.SubElement(modelo, "pose").text = serie(pose)
    return ET.SubElement(modelo, "link", name="cuerpo")


def agregar_caja(enlace, nombre, centro, dimensiones, color):
    if len(dimensiones) != 3 or not np.isfinite(dimensiones).all() or min(dimensiones) <= 0.:
        raise ValueError(f"Las dimensiones de {nombre} deben ser positivas y finitas.")
    for elemento in ("collision", "visual"):
        componente = ET.SubElement(enlace, elemento, name=nombre)
        ET.SubElement(componente, "pose").text = serie((*centro, 0., 0., 0.))
        caja = ET.SubElement(ET.SubElement(componente, "geometry"), "box")
        ET.SubElement(caja, "size").text = serie(dimensiones)
        if elemento == "visual":
            material = ET.SubElement(componente, "material")
            ET.SubElement(material, "ambient").text = color
            ET.SubElement(material, "diffuse").text = color
            ET.SubElement(material, "specular").text = ".15 .15 .15 1"


def crear_soporte(mundo, nombre, soporte):
    largo, ancho, altura = soporte["dimensiones_m"]
    espesor_base, espesor_superior = .033 * altura, .041 * altura
    tubo = .56 * min(largo, ancho)
    columna = altura - espesor_base - espesor_superior
    lateral, superior = COLORES_SOPORTE[soporte["nombre"]]
    pose = [*soporte["centro_m"], 0., 0., soporte["yaw_rad"]]
    enlace = crear_modelo(mundo, nombre, pose)
    agregar_caja(enlace, "placa_base", (0., 0., (espesor_base - altura) / 2.),
                 (largo, ancho, espesor_base), COLOR_ACERO)
    agregar_caja(enlace, "columna", (0., 0., (espesor_base - espesor_superior) / 2.),
                 (tubo, tubo, columna), lateral)
    agregar_caja(enlace, "placa_superior", (0., 0., (altura - espesor_superior) / 2.),
                 (largo, ancho, espesor_superior), superior)


def leer_cupon(origen, brazo):
    with (origen / "registro_ros_m17.csv").open(encoding="utf-8", newline="") as archivo:
        maniobra = [float(fila["t_s"]) for fila in csv.DictReader(archivo) if fila["modo"] == "manipulacion"]
    if not maniobra:
        raise ValueError("No hay una fase de manipulación registrada.")
    with (brazo / "traza_brazo.csv").open(encoding="utf-8", newline="") as archivo:
        traza = np.array([[float(fila[k]) for k in ("t_s", *CLAVES_POSE)] for fila in csv.DictReader(archivo)])
    if len(traza) < 2 or not np.isfinite(traza).all() or np.any(np.diff(traza[:, 0]) <= 0.):
        raise ValueError("El cupón requiere una traza con poses finitas y sellos crecientes.")
    if traza[0, 0] < 0. or maniobra[0] + traza[-1, 0] > maniobra[-1] + 2. * PASO_S + .2:
        raise ValueError("La traza del cupón debe corresponder a la ventana de manipulación.")
    traza[:, 0] += maniobra[0]
    traza[:, 4:] = np.unwrap(traza[:, 4:], axis=0)
    return traza


def pose_interpolada(traza, instante):
    return [float(np.interp(instante, traza[:, 0], eje)) for eje in traza[:, 1:].T]


def desplazar_cruce(mundo, inicio):
    obstaculo = mundo.find("model[@name='m23_obstaculo_cruce']")
    if obstaculo is None:
        return
    plugin = obstaculo.find("plugin[@name='aether::CruceMovil']")
    if plugin is None:
        return
    comienzo, fin = (float(plugin.findtext(campo)) for campo in ("t_inicio_s", "t_final_s"))
    a, b = (np.fromstring(plugin.findtext(campo), sep=" ") for campo in ("inicio_m", "fin_m"))
    u = np.clip((inicio - comienzo) / (fin - comienzo), 0., 1.)
    centro = a + u * (b - a)
    obstaculo.find("pose").text = serie((*centro, 0., 0., 0.))
    if inicio >= fin:
        obstaculo.remove(plugin)
        return
    plugin.find("inicio_m").text = serie(centro)
    plugin.find("t_inicio_s").text = serie((max(0., comienzo - inicio),))
    plugin.find("t_final_s").text = serie((fin - inicio,))


def preparar(origen, brazo, destino, horizonte=None, ventana=None):
    if ventana is not None and horizonte is not None:
        raise ValueError("Elige un horizonte o una ventana de adquisición.")
    inicio, fin = ventana if ventana is not None else (0., horizonte)
    if not math.isfinite(inicio) or inicio < 0. or (fin is not None and inicio >= fin):
        raise ValueError("La ventana debe tener inicio y fin crecientes en el reloj de la misión.")
    fuente = json.loads((origen / "parametros.json").read_text(encoding="utf-8"))
    escena = json.loads((brazo / "escena.json").read_text(encoding="utf-8"))
    traza = leer_cupon(origen, brazo)
    preparar_nube(origen, destino, fin)
    ruta_mundo = destino / "mundo_percepcion.sdf"
    arbol = ET.parse(ruta_mundo)
    mundo = arbol.find("world")
    robot = mundo.find("model[@name='aether']")
    enlace = robot.find("link[@name='base_link']")
    original = ET.parse(origen / fuente["mundo"])
    camara = deepcopy(original.find("./world/model[@name='aether']/link[@name='base_link']/sensor[@name='camera']"))
    camara.find("topic").text = CAMARA_TOPICO
    camara.find("update_rate").text = "5"
    for atributo, pixeles in zip(("width", "height"), CAMARA_RESOLUCION_PX, strict=True):
        camara.find(f"camera/image/{atributo}").text = str(pixeles)
    enlace.append(camara)

    modelos = []
    for soporte in escena["soportes"]:
        nombre = f"soporte_{soporte['nombre']}"
        crear_soporte(mundo, nombre, soporte)
        modelos.append(nombre)
    cupon = crear_modelo(mundo, NOMBRE_CUPON, pose_interpolada(traza, inicio))
    agregar_caja(cupon, "cupon", (0., 0., 0.), escena["objeto_dimensiones_m"], COLOR_CUPON)
    plugin = mundo.find("plugin[@name='aether::Percepcion']")
    ET.SubElement(plugin, "archivo_escena").text = "trazas_escena.txt"
    with (destino / "trazas_escena.txt").open("w", encoding="utf-8") as archivo:
        for fila in traza:
            archivo.write(f"{fila[0] - inicio:.12g} {NOMBRE_CUPON} {serie(fila[1:])}\n")

    archivo_parametros = destino / "parametros.json"
    parametros = json.loads(archivo_parametros.read_text(encoding="utf-8"))
    if inicio:
        poses = np.loadtxt(destino / "poses_m14.txt")
        robot.find("pose").text = serie(pose_interpolada(poses, inicio))
        poses[:, 0] -= inicio
        np.savetxt(destino / "poses_m14.txt", poses, fmt="%.12g")
        desplazar_cruce(mundo, inicio)
    duracion = parametros["tiempo_final_s"] - inicio
    pasos = math.ceil((duracion + PASO_S) / PASO_S)
    parametros.update(tiempo_final_s=duracion, pasos_gazebo=pasos,
                      t_origen_s=inicio, camara={"topic_gz": CAMARA_TOPICO, "frecuencia_Hz": 5,
                                                 "extrinseca_xyz_rpy": [float(v) for v in camara.findtext("pose").split()],
                                                 "fov_horizontal_rad": float(camara.findtext("camera/horizontal_fov")),
                                                 "resolucion_px": CAMARA_RESOLUCION_PX},
                      escena_manipulacion={"soportes": modelos, "cupon": NOMBRE_CUPON,
                                           "inicio_traza_mision_s": float(traza[0, 0]),
                                           "fin_traza_mision_s": float(traza[-1, 0])})
    archivo_parametros.write_text(json.dumps(parametros, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    ET.indent(arbol)
    arbol.write(ruta_mundo, encoding="utf-8", xml_declaration=True)
    return pasos


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("origen", type=Path, help="Carpeta de la corrida cerrada.")
    cli.add_argument("brazo", type=Path, help="Carpeta de la traza de Simscape.")
    cli.add_argument("destino", type=Path, help="Carpeta donde Gazebo registra los sensores.")
    limites = cli.add_mutually_exclusive_group()
    limites.add_argument("--horizonte", type=float)
    limites.add_argument("--ventana", type=float, nargs=2, metavar=("INICIO", "FIN"))
    args = cli.parse_args()
    print(preparar(args.origen.resolve(), args.brazo.resolve(), args.destino.resolve(), args.horizonte, args.ventana))


if __name__ == "__main__":
    main()
