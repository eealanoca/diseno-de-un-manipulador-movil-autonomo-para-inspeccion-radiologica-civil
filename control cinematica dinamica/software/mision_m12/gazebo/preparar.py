"""Crea el SDF reproducible del robot estibado, sensores y trayectoria prescrita."""
import argparse
import csv
import json
import os
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from telemetria import sensor


def valor(padre,nombre,texto):
    ET.SubElement(padre,nombre).text=str(texto)


def nums(a):
    return " ".join(f"{q:.8g}" for q in a)


def copiar_modelo(out,destino):
    world=ET.parse(out/"celda_irradiacion.sdf").find("world")
    world.set("name","aether_m12")
    for m in world.findall("model"):
        key=m.get("name")
        # Vista de cubierta retirada para la misión. Las paredes visuales
        # permanecen en la cámara y en el LiDAR nativo.
        if key.startswith(("cubierta_","cubierta")):
            for vis in m.findall("link/visual"):
                m.find("link").remove(vis)
        for f in m.findall(".//uri"):
            f.text=os.path.relpath(out/f.text,destino)
    physics=ET.SubElement(world,"physics",name="prescrita",type="dart")
    valor(physics,"max_step_size",.05)
    valor(physics,"real_time_factor",0)
    for p,n in (("physics","Physics"),("user-commands","UserCommands"),
                ("scene-broadcaster","SceneBroadcaster")):
        ET.SubElement(world,"plugin",filename=f"gz-sim-{p}-system",name=f"gz::sim::systems::{n}")
    sens=ET.SubElement(world,"plugin",filename="gz-sim-sensors-system",name="gz::sim::systems::Sensors")
    valor(sens,"render_engine","ogre2")
    play=ET.SubElement(world,"plugin",filename="libaether_reproducir.so",name="aether::Reproducir")
    valor(play,"nombre","aether")
    valor(play,"trayectoria","trayectoria_gazebo.txt")
    valor(play,"resultado","gazebo_m12.json")

    escena=json.loads((out/"escena_render.json").read_text())
    start=np.asarray(escena["frames"][0]["m"]).reshape(-1,3,4)
    base=start[0]
    model=ET.SubElement(world,"model",name="aether")
    valor(model,"static","true")
    valor(model,"pose",nums([*base[:,3],*Rotation.from_matrix(base[:,:3]).as_euler("xyz")]))
    rigid=ET.SubElement(model,"link",name="base_link")
    for i,data in enumerate(escena["mallas_robot"][:-1]):
        R=base[:,:3].T
        t=start[i]
        r=Rotation.from_matrix(R@t[:,:3]).as_euler("xyz")
        p=R@(t[:,3]-base[:,3])
        for j,mesh in enumerate(data["piezas"]):
            visual=ET.SubElement(rigid,"visual",name=f"{data['nombre']}_{j}")
            valor(visual,"pose",nums([*p,*r]))
            geo=ET.SubElement(visual,"geometry")
            valor(ET.SubElement(geo,"mesh"),"uri",os.path.relpath((out/mesh["malla"]).resolve(),destino))
            ma=ET.SubElement(visual,"material")
            valor(ma,"diffuse",nums([*mesh["color"],1]))
    urdf=out/"aether_m12.urdf"
    for name,tipo,hz in (("lidar","gpu_lidar",10.),("camera","camera",3.0)):
        s=ET.SubElement(rigid,"sensor",name=name,type=tipo)
        pos,rpy=sensor(urdf,name)
        valor(s,"pose",nums([*pos,*rpy]))
        valor(s,"topic","/aether/gz/scan" if name=="lidar" else "/aether/gz/camera")
        valor(s,"update_rate",hz)
        valor(s,"always_on","true")
        if name=="lidar":
            geom=ET.SubElement(s,"lidar")
            h=ET.SubElement(ET.SubElement(geom,"scan"),"horizontal")
            valor(h,"samples",91);valor(h,"min_angle",-1.308996939);valor(h,"max_angle",1.308996939)
            ranges=ET.SubElement(geom,"range")
            valor(ranges,"min",.04);valor(ranges,"max",4.0);valor(ranges,"resolution",.01)
        else:
            cam=ET.SubElement(s,"camera")
            valor(cam,"horizontal_fov",1.186823891)
            im=ET.SubElement(cam,"image");valor(im,"width",128);valor(im,"height",72);valor(im,"format","R8G8B8")
            clip=ET.SubElement(cam,"clip");valor(clip,"near",.075);valor(clip,"far",22)
    node=ET.Element("sdf",version="1.9");node.append(world)
    ET.indent(node)
    ET.ElementTree(node).write(destino/"aether_m12.sdf",encoding="utf-8",xml_declaration=True)
    with (out/"multibody.csv").open(newline="") as f:
        table=list(csv.DictReader(f))
    with (destino/"trayectoria_gazebo.txt").open("w") as f:
        for row in table:
            f.write(" ".join(row[k] for k in ("t_s","x_m","y_m","yaw_rad"))+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("salida",type=Path)
    a=p.parse_args()
    out=a.salida.resolve()
    carpeta=out/"gazebo"
    carpeta.mkdir(exist_ok=True)
    copiar_modelo(out,carpeta)
