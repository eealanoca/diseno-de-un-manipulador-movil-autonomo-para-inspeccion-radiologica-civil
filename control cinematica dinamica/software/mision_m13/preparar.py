"""Exporta el caso JS6300 con dinámica planar y sensores de Gazebo."""
import argparse
import importlib.util
import json
import math
import os
import warnings
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

SOURCE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location(
    "exportador_m12", SOURCE.parent / "mision_m12/gazebo/preparar.py"
)
exportador = importlib.util.module_from_spec(spec)
spec.loader.exec_module(exportador)
valor, nums = exportador.valor, exportador.nums


def caja(link, nombre, dimensiones, centro, rpy, color, emision=None):
    visual = ET.SubElement(link, "visual", name=nombre)
    valor(visual, "pose", nums([*centro, *rpy]))
    valor(ET.SubElement(ET.SubElement(visual, "geometry"), "box"), "size", nums(dimensiones))
    material = ET.SubElement(visual, "material")
    valor(material, "ambient", nums(color))
    valor(material, "diffuse", nums(color))
    if emision:
        valor(material, "emissive", nums(emision))


def marcadores(world, objetivo):
    modelo = ET.SubElement(world, "model", name="testigo_inspeccion")
    valor(modelo, "static", "true")
    link = ET.SubElement(modelo, "link", name="tarjeta")
    x, y, z = objetivo
    caja(link, "fondo", (.015, .26, .22), (x+.012, y, z+.05), (0, 0, 0), (.07, .09, .12, 1))
    for nombre, offset, color in (
        ("cian", -.059, (.015, .90, .88, 1)), ("fucsia", .059, (.95, .022, .65, 1))
    ):
        caja(link, nombre, (.004, .098, .17), (x+.023, y+offset, z+.05),
             (0,0,0), color, color)


def sensor_fijo(world, nombre, pos, rpy, fov):
    model = ET.SubElement(world, "model", name=nombre)
    valor(model, "static", "true")
    valor(model, "pose", nums([*pos, *rpy]))
    link = ET.SubElement(model, "link", name="soporte")
    s = ET.SubElement(link, "sensor", name=nombre, type="camera")
    valor(s, "topic", f"/aether/gz/{nombre}")
    valor(s, "always_on", "true")
    valor(s, "update_rate", 1.5)
    cam = ET.SubElement(s, "camera")
    valor(cam, "horizontal_fov", fov)
    im = ET.SubElement(cam, "image")
    for k, x in (("width",600),("height",420),("format","R8G8B8")):
        valor(im,k,x)
    clip = ET.SubElement(cam, "clip")
    valor(clip, "near", .10)
    valor(clip, "far", 90)


def modelo_inercial(robot, link, urdf, escena):
    root = ET.parse(urdf).getroot()
    frames = np.asarray(escena["frames"][0]["m"]).reshape(-1,3,4)
    rotation = frames[0,:, :3].T
    positions = []
    tensors = []
    masses = []
    for i, mesh in enumerate(escena["mallas_robot"]):
        inertial = root.find(f"link[@name='{mesh['nombre']}']/inertial")
        mass = float(inertial.find("mass").get("value"))
        params = inertial.find("inertia").attrib
        tensor = np.array([[float(params[k]) for k in row] for row in
                           (("ixx","ixy","ixz"),("ixy","iyy","iyz"),("ixz","iyz","izz"))])
        origin = inertial.find("origin")
        xyz = np.fromstring(origin.get("xyz"), sep=" ")
        frame = rotation @ frames[i,:, :3]
        rot = frame @ Rotation.from_euler("xyz",np.fromstring(origin.get("rpy"),sep=" ")).as_matrix()
        pos = rotation @ (frames[i,:,3]-frames[0,:,3])+frame@xyz
        positions.append(pos)
        tensors.append(rot@tensor@rot.T)
        masses.append(mass)
    mass = sum(masses)
    center = np.average(positions, axis=0, weights=masses)
    tensor = np.zeros((3,3))
    for m, pos, I in zip(masses, positions, tensors):
        d = pos-center
        tensor += I + m*(d@d*np.eye(3)-np.outer(d,d))
    inertial = ET.SubElement(link, "inertial")
    valor(inertial, "pose", nums([*center,0,0,0]))
    valor(inertial, "mass", f"{mass:.12g}")
    inertia = ET.SubElement(inertial, "inertia")
    for k, (i,j) in zip(("ixx","ixy","ixz","iyy","iyz","izz"), ((0,0),(0,1),(0,2),(1,1),(1,2),(2,2))):
        valor(inertia,k,f"{tensor[i,j]:.12g}")
    cargo = frames[-1]
    p = rotation @ (cargo[:,3]-frames[0,:,3])
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore",message="Gimbal lock detected.*",category=UserWarning)
        rpy = Rotation.from_matrix(rotation@cargo[:,:3]).as_euler("xyz")
    caja(link,"portacarga_2kg",(.08,.12,.06),p,rpy,(.29,.38,.45,1))
    collision = ET.SubElement(link,"collision",name="huella")
    valor(collision,"pose","0 0 .135 0 0 0")
    cylinder = ET.SubElement(ET.SubElement(collision,"geometry"),"cylinder")
    valor(cylinder,"radius",.313)
    valor(cylinder,"length",.25)
    return {"masa_compuesta_kg":mass,"lastre_kg":masses[-1],"centro_m":center.tolist(),
            "inercia_kg_m2":tensor.tolist(),"radio_contacto_m":.313,
            "pose_inicial":[*frames[0,:2,3], float(Rotation.from_matrix(frames[0,:,:3]).as_euler("xyz")[2])]}


def crear(origen, salida, variante):
    salida.mkdir(parents=True,exist_ok=True)
    escena = json.loads((origen/"escena_render.json").read_text())
    anterior = origen/"gazebo/aether_m12.sdf"
    sdf = ET.parse(anterior)
    world = sdf.find("world")
    world.set("name","js6300_m13")
    world.find("physics/max_step_size").text = "0.10"
    for uri in world.findall(".//uri"):
        uri.text = os.path.relpath((anterior.parent/uri.text).resolve(), salida)
    world.remove(world.find("plugin[@name='aether::Reproducir']"))
    plugin = ET.SubElement(world,"plugin",filename="libaether_lazo.so",name="aether::Lazo")
    valor(plugin,"robot","aether")
    robot = world.find("model[@name='aether']")
    robot.find("static").text = "false"
    link = robot.find("link")
    valor(link,"gravity","false")
    metadatos = modelo_inercial(robot,link,origen/"aether_m12.urdf",escena)
    s = link.find("sensor[@name='camera']")
    s.find("update_rate").text = "5"
    # Ajuste angular del soporte virtual para encuadrar el frente del bastidor.
    cpose=np.fromstring(s.findtext("pose"),sep=" ")
    cpose[4]=-math.pi/60
    s.find("pose").text=nums(cpose)
    urdf = ET.parse(origen/"aether_m12.urdf")
    urdf.find("joint[@name='fijo_camera_link']/origin").set("rpy",nums(cpose[3:]))
    for m in urdf.findall(".//mesh"):
        m.set("filename",os.path.relpath((origen/m.get("filename")).resolve(),salida))
    ET.indent(urdf)
    urdf.write(salida/"aether_js6300_m13.urdf",encoding="utf-8",xml_declaration=True)
    s.find("camera/image/width").text = "320"
    s.find("camera/image/height").text = "192"
    for rig in link.findall("visual"):
        rig.find("material").append(ET.Element("specular"))
        rig.find("material/specular").text = ".22 .22 .22 1"
    objetivo = escena["inspeccion"]["objetivo_m"]
    if variante!="sin_tarjeta":
        marcadores(world,objetivo)
    if variante=="obstaculo":
        block=ET.SubElement(world,"model",name="obstaculo_temporal")
        valor(block,"static","true")
        valor(block,"pose",".75 5.20 .22 0 0 0")
        b=ET.SubElement(block,"link",name="caja")
        caja(b,"tapa",(.35,.32,.44),(0,0,0),(0,0,0),(.83,.53,.17,1))
        valor(ET.SubElement(ET.SubElement(ET.SubElement(b,"collision",name="volumen"),"geometry"),"box"),
              "size",".35 .32 .44")

    sensor_fijo(world,"planta",(7.10,6.70,40.),(0,math.pi/2,math.pi/2),.50)
    sensor_fijo(world,"perspectiva",(11.35,3.45,8.30),(0,1.061,2.235),.86)
    estaciones = escena["estaciones"]
    puntos = [estaciones[k] for k in ("base","reconocimiento","umbral","aproximacion","inspeccion")]
    if variante=="sin_tarjeta":
        origen = puntos[-1]
        robot.find("pose").text = nums([*origen[:2],0,0,0,origen[2]])
        puntos = [origen for _ in puntos]
        metadatos["pose_inicial"] = origen
    ET.indent(sdf)
    sdf.write(salida/"js6300_m13.sdf",encoding="utf-8",xml_declaration=True)
    metadatos.update({"paso_gazebo_s":.10,"periodo_control_s":.20,"puntos":puntos,
                      "objetivo":objetivo,"variante":variante,"inclinacion_camara_deg":-3.,
                      "origen_urdf":"aether_js6300_m13.urdf"})
    (salida/"parametros.json").write_text(json.dumps(metadatos,indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("origen",type=Path)
    p.add_argument("salida",type=Path)
    p.add_argument("--variante",choices=("nominal","obstaculo","sin_tarjeta"),default="nominal")
    a=p.parse_args()
    crear(a.origen.resolve(), a.salida.resolve(), a.variante)
