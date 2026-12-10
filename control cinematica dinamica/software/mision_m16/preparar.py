"""Añade el dosímetro virtual al banco M14 sin modificar la geometría del recinto."""

import argparse
import hashlib
import json
import os
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from dosimetro import DOSIMETRO_XYZ_M

BASE = Path(__file__).resolve().parents[2]
ROOT = BASE.parent
MEDIDAS_M = np.array([.043, .034, .020])
MASA_KG = .035
ARCHIVO_CAMPO = BASE / "estudios/js6300_m12/campo/campo_si.npz"


def vec(valores):
    return " ".join(format(float(v), ".12g") for v in valores)


def poner(elemento, etiqueta, valor):
    ET.SubElement(elemento, etiqueta).text = str(valor)


def caja_sdf(enlace, nombre, xyz, medidas, color):
    visual = ET.SubElement(enlace, "visual", name=nombre)
    poner(visual, "pose", vec([*xyz, 0., 0., 0.]))
    poner(ET.SubElement(ET.SubElement(visual, "geometry"), "box"), "size", vec(medidas))
    material = ET.SubElement(visual, "material")
    poner(material, "ambient", color)
    poner(material, "diffuse", color)


def reubicar(ruta, origen, destino):
    objetivo = (origen/ruta).resolve(strict=True)
    return os.path.relpath(objetivo, destino)


def escribir(xml, archivo):
    ET.indent(xml)
    xml.write(archivo, encoding="utf-8", xml_declaration=True)


def preparar(origen, salida, caso):
    salida.mkdir(parents=True, exist_ok=True)
    cfg = json.loads((origen / "parametros.json").read_text())
    world = ET.parse(origen / cfg["mundo"])
    escenario = world.find("world")
    escenario.set("name", "js6300_m16")
    robot = escenario.find("model[@name='aether']")
    base = robot.find("link[@name='base_link']")
    xyz = np.array(DOSIMETRO_XYZ_M)
    frame = ET.SubElement(robot, "frame", name="dosimetro_link", attached_to="base_link")
    poner(frame, "pose", vec([*xyz, 0., 0., 0.]))
    caja_sdf(base, "dosimetro_embarcado", xyz, MEDIDAS_M, ".08 .34 .45 1")
    caja_sdf(base, "soporte_dosimetro", xyz-[0., 0., .018], [.047, .038, .016], ".30 .31 .34 1")
    caja_sdf(base, "visor_dosimetro", xyz+[0., 0., .0102], [.022, .019, .001], ".28 .76 .79 1")
    # La masa incluye el encapsulado virtual, la fijación y el cable corto.
    masa = cfg["masa_compuesta_kg"]
    centro = np.array(cfg["centro_m"])
    nuevo_centro = (masa*centro + MASA_KG*xyz) / (masa+MASA_KG)
    tensor_propio = np.diag(MASA_KG*(np.sum(MEDIDAS_M**2)-MEDIDAS_M**2)/12.)
    tensor_compuesto = np.array(cfg["inercia_kg_m2"]) + tensor_propio
    for m, c in [(masa, centro), (MASA_KG, xyz)]:
        r = c - nuevo_centro
        tensor_compuesto += m*(np.dot(r,r)*np.eye(3) - np.outer(r,r))
    inercia = base.find("inertial")
    inercia.find("mass").text = str(masa+MASA_KG)
    inercia.find("pose").text = vec([*nuevo_centro, 0., 0., 0.])
    for i, eje in enumerate("xyz"):
        for j, otro in enumerate("xyz"):
            if i <= j:
                inercia.find(f"inertia/i{eje}{otro}").text = str(tensor_compuesto[i,j])
    contacto = escenario.find("plugin[@name='aether::Lazo']/contacto_orugas")
    contacto.find("masa").text = str(masa+MASA_KG)
    contacto.find("inercia_z").text = str(tensor_compuesto[2,2])
    pose = np.fromstring(robot.findtext("pose"), sep=" ")
    pose[2] -= MASA_KG*9.80665 / (12*float(contacto.findtext("rigidez_punto")))
    robot.find("pose").text = vec(pose)
    for uri in world.iter("uri"):
        uri.text = reubicar(uri.text, origen, salida)
    escribir(world, salida / "js6300_m16.sdf")

    urdf = ET.parse(origen / cfg["origen_urdf"])
    modelo = urdf.getroot()
    sensor = ET.SubElement(modelo, "link", name="dosimetro_link")
    visual = ET.SubElement(sensor, "visual")
    ET.SubElement(ET.SubElement(visual, "geometry"), "box", size=vec(MEDIDAS_M))
    material = ET.SubElement(visual, "material", name="carcasa_dosimetro")
    ET.SubElement(material, "color", rgba=".08 .34 .45 1")
    inercia = ET.SubElement(sensor, "inertial")
    ET.SubElement(inercia, "mass", value=str(MASA_KG))
    ET.SubElement(inercia, "inertia", ixx=str(tensor_propio[0,0]), ixy="0", ixz="0",
                  iyy=str(tensor_propio[1,1]), iyz="0", izz=str(tensor_propio[2,2]))
    junta = ET.SubElement(modelo, "joint", name="fijo_dosimetro_link", type="fixed")
    ET.SubElement(junta, "parent", link="base_link")
    ET.SubElement(junta, "child", link="dosimetro_link")
    ET.SubElement(junta, "origin", xyz=vec(xyz), rpy="0 0 0")
    for malla in urdf.iter("mesh"):
        malla.set("filename", reubicar(malla.get("filename"), origen, salida))
    escribir(urdf, salida / "aether_js6300_m16.urdf")

    cfg["contacto_orugas"].update(masa=masa+MASA_KG, inercia_z=tensor_compuesto[2,2])
    cfg.update(
        mundo="js6300_m16.sdf", origen_urdf="aether_js6300_m16.urdf",
        variante=caso, masa_compuesta_kg=masa+MASA_KG, centro_m=nuevo_centro.tolist(),
        inercia_kg_m2=tensor_compuesto.tolist(),
        campo_openmc=str(ARCHIVO_CAMPO.relative_to(ROOT)),
        sha256_campo_openmc=hashlib.sha256(ARCHIVO_CAMPO.read_bytes()).hexdigest(),
        montaje_dosimetro={"marco": "dosimetro_link", "base": "base_link",
                            "xyz_m": xyz.tolist(), "envolvente_m": MEDIDAS_M.tolist(), "masa_kg": MASA_KG},
        dosis={
            "k_sigma": 2.,
            "tasa_sin_soporte_Gy_s": None if caso == "sin_soporte" else .001,
            "presupuesto_Gy": {"general": 8., "camara": 1.8 if caso == "reserva_baja" else 6.},
            "velocidades_m_s": [.35, .46],
            "umbral_acelerar": .68,
            "factor_retorno": 1.25,
            "espera_contingencia_s": 1.5,
            "anticipacion_m": .75,
            "paso_perfil_m": .08,
            "fraccion_velocidad_efectiva": .76,
            "giro_estimado_rad_s": .42,
            "asentamiento_s": 1.2,
            "espera_inspeccion_s": 3.,
            "tolerancia_hito_m": .075,
            "tolerancia_base_m": .012,
        },
    )
    (salida / "parametros.json").write_text(json.dumps(cfg, ensure_ascii=False, indent=2)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("origen", type=Path)
    parser.add_argument("salida", type=Path)
    parser.add_argument("--caso", choices=("nominal", "reserva_baja", "sin_soporte"), required=True)
    args = parser.parse_args()
    preparar(args.origen, args.salida, args.caso)
