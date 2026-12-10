"""Deriva M14 del JS6300 con gravedad, huellas y textura de contacto equivalente."""
import argparse
import importlib.util
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
spec=importlib.util.spec_from_file_location("escena_m13",HERE.parent/"mision_m13/preparar.py")
m13=importlib.util.module_from_spec(spec)
spec.loader.exec_module(m13)
valor, nums=m13.valor,m13.nums


def caja_colision(link, nombre, pose, size):
    c=ET.SubElement(link,"collision",name=nombre)
    valor(c,"pose",nums([*pose,0,0,0]))
    valor(ET.SubElement(ET.SubElement(c,"geometry"),"box"),"size",nums(size))


def crear(origen, salida, variante, paso):
    horizonte_orden=.20
    ciclos=round(horizonte_orden/paso)
    if not (0<paso<=.01 and math.isclose(ciclos*paso,horizonte_orden,abs_tol=1e-9)):
        raise ValueError("El paso debe dividir 0,20 s y ser a lo sumo 0,01 s")
    piloto=variante=="contacto"
    m13.crear(origen,salida,"nominal" if piloto else variante)
    cfg=json.loads((salida/"parametros.json").read_text())
    anterior=salida/"js6300_m13.sdf"
    sdf=ET.parse(anterior)
    world=sdf.find("world")
    world.set("name","js6300_m14")
    valor(world,"gravity","0 0 -9.80665")
    world.find("physics/max_step_size").text=f"{paso:g}"
    world.find("physics").set("name","contacto_orugas")
    robot=world.find("model[@name='aether']")
    link=robot.find("link[@name='base_link']")
    link.find("gravity").text="true"
    link.remove(link.find("collision[@name='huella']"))
    r07=json.loads((ROOT/"mechanical system/cad/orugas6r/especificacion_r07.json").read_text())
    geom=r07["geometria_mm"]
    b=geom["centro_y_oruga"]*.001
    ancho=geom["ancho_oruga"]*.001
    a=r07["maniobra_r04"]["semi_apoyo_m"][0]
    radio=geom["paso_eslabon"]*.001/(2*math.sin(math.pi/geom["dientes_motriz"]))
    for lado, signo in (("izquierda",1),("derecha",-1)):
        caja_colision(link,"proteccion_"+lado,(0,signo*b,.071),(.418,ancho,.120))
    caja_colision(link,"casco",(0,0,.15),(.417,.276,.189))
    motorMax=r07["dimensionamiento"]["par_nominal_traccion_Nm"]/radio
    params={
        "masa":cfg["masa_compuesta_kg"],"inercia_z":cfg["inercia_kg_m2"][2][2],
        "semivia":b,"semihuella":a-geom["paso_eslabon"]*.001,
        "semiancho_muestreo":ancho/3,"rigidez_punto":15000,
        "amortiguamiento_punto":220,"mu_x":.62,"mu_y":.50,"escala_lateral":.22,
        "fuerza_motor":motorMax,"muestras_por_orden":ciclos,"piloto":str(piloto).lower(),
    }
    plugin=world.find("plugin[@name='aether::Lazo']")
    contact=ET.SubElement(plugin,"contacto_orugas")
    for k,v in params.items():
        valor(contact,k,v)
    for modelo in world.findall("model"):
        if not modelo.get("name").startswith("losa_"):
            continue
        p=np.fromstring(modelo.findtext("pose"),sep=" ")
        l=np.fromstring(modelo.findtext("link/collision/geometry/box/size"),sep=" ")
        if p.shape!=(6,) or not np.allclose(p[3:],0):
            raise ValueError("El suelo del JS6300 debe estar alineado con los ejes")
        tramo=ET.SubElement(contact,"losa")
        valor(tramo,"min",nums(p[:3]-l/2))
        valor(tramo,"max",nums(p[:3]+l/2))
    p=np.fromstring(robot.findtext("pose"),sep=" ")
    p[2]=-params["masa"]*9.80665/(12*params["rigidez_punto"])
    robot.find("pose").text=nums(p)
    if piloto:
        world.remove(world.find("plugin[@name='gz::sim::systems::Sensors']"))
        for modelo in list(world.findall("model")):
            if modelo.get("name") in ("planta","perspectiva"):
                world.remove(modelo)
        for sensor in link.findall("sensor"):
            link.remove(sensor)
    ET.indent(sdf)
    sdf.write(salida/"js6300_m14.sdf",encoding="utf-8",xml_declaration=True)
    anterior.unlink()
    urdf=salida/"aether_js6300_m14.urdf"
    (salida/"aether_js6300_m13.urdf").replace(urdf)
    cfg.pop("radio_contacto_m",None)
    cfg.update(paso_gazebo_s=paso, mundo="js6300_m14.sdf",
               origen_urdf=urdf.name, variante=variante, contacto_orugas=params,
               tolerancias_llegada_m=[.024,.012])
    (salida/"parametros.json").write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("origen",type=Path)
    p.add_argument("salida",type=Path)
    p.add_argument("--variante",choices=("nominal","contacto","obstaculo","sin_tarjeta"),default="nominal")
    p.add_argument("--paso",type=float,default=.01)
    a=p.parse_args()
    crear(a.origen.resolve(),a.salida.resolve(),a.variante,a.paso)
