"""Deriva la planta M17 del banco M16 y del montaje FreeCAD por manifiesto."""

import argparse
import json
import os
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

RAIZ = Path(__file__).resolve().parents[3]
MONTAJE = RAIZ / "mechanical system/estudios/js6300_m17/montaje.json"
INSTRUMENTO = Path(__file__).with_name("instrumento.json")
INDICES = [(i,j) for i in range(3) for j in range(i,3)]


def numeros(valores):
    return " ".join(format(float(v), ".14g") for v in valores)


def etiqueta(nodo, tag, valor):
    ET.SubElement(nodo, tag).text = str(valor)


def masa_urdf(inercial):
    origen = inercial.find("origin")
    tensor = np.array([[float(inercial.find("inertia").get(f"i{min(a,b)}{max(a,b)}"))
                        for b in "xyz"] for a in "xyz"])
    return (float(inercial.find("mass").get("value")),
            np.fromstring(origen.get("xyz") if origen is not None else "0 0 0", sep=" "), tensor)


def guardar_inercia_urdf(nodo, conjunto):
    m, c, I = conjunto
    ET.SubElement(nodo, "mass", value=str(m))
    ET.SubElement(nodo, "origin", xyz=numeros(c), rpy="0 0 0")
    ET.SubElement(nodo, "inertia", {f"i{'xyz'[i]}{'xyz'[j]}": str(I[i,j]) for i,j in INDICES})


def trasladar(m, c, I, referencia):
    d = c-referencia
    return I+m*(d@d*np.eye(3)-np.outer(d,d))


def componer(cuerpos):
    masa = sum(p[0] for p in cuerpos)
    centro = sum(p[0]*p[1] for p in cuerpos)/masa
    tensor = sum(trasladar(*p, centro) for p in cuerpos)
    if masa<=0 or np.linalg.eigvalsh(tensor).min()<=0:
        raise ValueError("Propiedades inerciales de masa o tensor inválidas")
    return masa, centro, tensor


def ficha(componente):
    return (float(componente["masa_kg"]), np.array(componente["centro_m"]),
            np.array(componente["inercia_kg_m2"]))


def localizar(ruta, origen, salida):
    return os.path.relpath((origen/ruta).resolve(strict=True), salida)


def guardar(xml, ruta):
    ET.indent(xml)
    xml.write(ruta, encoding="utf-8", xml_declaration=True)


def poner_visual_urdf(nodo, nombre, malla, rgba, origen):
    visual = ET.SubElement(nodo,"visual",name=nombre)
    ET.SubElement(visual,"origin",xyz=numeros(origen),rpy="0 0 0")
    ET.SubElement(ET.SubElement(visual,"geometry"),"mesh",filename=malla)
    material = ET.SubElement(visual,"material",name=nombre)
    ET.SubElement(material,"color",rgba=numeros(rgba))


def poner_visual_sdf(nodo, nombre, malla, rgba):
    visual = ET.SubElement(nodo,"visual",name=nombre)
    mesh = ET.SubElement(ET.SubElement(visual,"geometry"),"mesh")
    etiqueta(mesh, "uri", malla)
    material = ET.SubElement(visual,"material")
    etiqueta(material,"ambient",numeros(rgba))
    etiqueta(material,"diffuse",numeros(rgba))


def preparar(origen, salida, caso, montaje, instrumento):
    salida.mkdir(parents=True, exist_ok=True)
    datos = json.loads(montaje.read_text())
    instrumento = json.loads(instrumento.read_text())
    config = json.loads((origen/"parametros.json").read_text())
    if datos["modelo"] != instrumento["modelo"]:
        raise ValueError("Referencia diferente entre montaje e instrumento")
    if datos["validacion"]["solapamientos_mm3"]:
        raise ValueError("El montaje CAD tiene colisiones")
    urdf = ET.parse(origen/config["origen_urdf"])
    for malla in urdf.iter("mesh"):
        malla.set("filename", localizar(malla.get("filename"), origen, salida))
    robot_urdf = urdf.getroot()
    robot_urdf.set("name","aether_js6300_m17")
    base = robot_urdf.find("link[@name='base_link']")
    previa_base = masa_urdf(base.find("inertial"))
    antiguo = robot_urdf.find("link[@name='dosimetro_link']")
    viejo = masa_urdf(antiguo.find("inertial"))
    viejo_xyz = np.array(config["montaje_dosimetro"]["xyz_m"])
    robot_urdf.remove(antiguo)
    robot_urdf.remove(robot_urdf.find("joint[@name='fijo_dosimetro_link']"))
    for hijo in list(base):
        base.remove(hijo)
    base_nueva = ficha(datos["base_existente"])
    guardar_inercia_urdf(ET.SubElement(base,"inertial"), base_nueva)
    for entrada in datos["visuales_base"]:
        nombre = Path(entrada["archivo"]).stem
        ruta = localizar("mallas/"+entrada["archivo"], montaje.parent, salida)
        poner_visual_urdf(base, nombre, ruta, entrada["rgba"], [0.,0.,0.])

    xyz = np.array(datos["centro_sensible_m"])
    conjunto = [ficha(p) for p in datos["agregado"]]
    masa_inst, centro_inst, inercia_inst = componer(conjunto)
    dosimetro = ET.SubElement(robot_urdf,"link",name="dosimetro_link")
    guardar_inercia_urdf(ET.SubElement(dosimetro,"inertial"),
                       (masa_inst, centro_inst-xyz, inercia_inst))
    for pieza in datos["agregado"]:
        archivo = localizar("mallas/"+pieza["archivo"], montaje.parent, salida)
        poner_visual_urdf(dosimetro, pieza["id"], archivo, pieza["rgba"], -xyz)
    collision = ET.SubElement(dosimetro, "collision", name="envolvente_cabezal")
    ET.SubElement(collision,"origin",xyz="0 0 0",rpy="0 1.5707963267949 0")
    ET.SubElement(ET.SubElement(collision,"geometry"),"cylinder",
                  radius=str(datos["cabezal_diametro_mm"]/2000),
                  length=str(datos["cabezal_longitud_mm"]/1000))
    interfaz = next(c for c in datos["agregado"] if c["id"]=="DM02")
    collision = ET.SubElement(dosimetro, "collision", name="envolvente_interfaz")
    ET.SubElement(collision,"origin",xyz=numeros(np.array(interfaz["centro_m"])-xyz),rpy="0 0 0")
    ET.SubElement(ET.SubElement(collision,"geometry"),"box",
                  size=numeros(np.array(datos["caja_interfaz_mm"])/1000))
    fijo = ET.SubElement(robot_urdf,"joint",name="fijo_dosimetro_link",type="fixed")
    ET.SubElement(fijo,"parent",link="base_link")
    ET.SubElement(fijo,"child",link="dosimetro_link")
    ET.SubElement(fijo,"origin",xyz=numeros(xyz),rpy="0 0 0")
    guardar(urdf, salida/"aether_js6300_m17.urdf")

    sdf = ET.parse(origen/config["mundo"])
    for uri in sdf.iter("uri"):
        uri.text = localizar(uri.text, origen, salida)
    world = sdf.find("world")
    world.set("name","js6300_m17")
    robot = world.find("model[@name='aether']")
    link = robot.find("link[@name='base_link']")
    frame = robot.find("frame[@name='dosimetro_link']")
    frame.find("pose").text = numeros([*xyz,0,0,0])
    for visual in link.findall("visual"):
        nombre = visual.get("name")
        if nombre.startswith(("base_e02_", "base_link_", "dosimetro_", "visor_dosimetro", "soporte_dosimetro")):
            link.remove(visual)
    for pieza in [*datos["visuales_base"],*datos["agregado"]]:
        nombre = pieza.get("id",Path(pieza["archivo"]).stem)
        poner_visual_sdf(link,nombre,localizar("mallas/"+pieza["archivo"], montaje.parent,salida),
                        pieza["rgba"])
    # Lleva las envolventes al enlace rígido que ya contiene la colisión del casco.
    for nombre,tipo,origen_geo,dims in (
        ("sonda_m17","cylinder",[*xyz,0,np.pi/2,0],
          {"radius":datos["cabezal_diametro_mm"]/2000,"length":datos["cabezal_longitud_mm"]/1000}),
        ("interfaz_m17","box",[*interfaz["centro_m"],0,0,0],
          {"size":numeros(np.array(datos["caja_interfaz_mm"])/1000)}),
    ):
        colis = ET.SubElement(link,"collision",name=nombre)
        etiqueta(colis,"pose",numeros(origen_geo))
        forma = ET.SubElement(ET.SubElement(colis,"geometry"),tipo)
        for clave,valor in dims.items():
            etiqueta(forma,clave,valor)
    m_antes = config["masa_compuesta_kg"]
    c_antes = np.array(config["centro_m"])
    I_antes = np.array(config["inercia_kg_m2"])
    masas_antiguas = [previa_base, (viejo[0], viejo[1]+viejo_xyz, viejo[2])]
    # Resta la base M16 y su caja virtual; conserva brazo estibado y carga.
    m_brazo = m_antes-sum(p[0] for p in masas_antiguas)
    c_brazo = (m_antes*c_antes - sum(p[0]*p[1] for p in masas_antiguas)) / m_brazo
    I_brazo = (trasladar(m_antes, c_antes, I_antes, c_brazo)
               -sum(trasladar(*p,c_brazo) for p in masas_antiguas))
    masa, centro, tensor = componer([(m_brazo, c_brazo, I_brazo), base_nueva,*conjunto])
    i = link.find("inertial")
    i.find("mass").text = str(masa)
    i.find("pose").text = numeros([*centro,0,0,0])
    for a,b in INDICES:
        i.find(f"inertia/i{'xyz'[a]}{'xyz'[b]}").text=str(tensor[a,b])
    contacto = world.find("plugin[@name='aether::Lazo']/contacto_orugas")
    contacto.find("masa").text = str(masa)
    contacto.find("inercia_z").text = str(tensor[2,2])
    pose = np.fromstring(robot.findtext("pose"),sep=" ")
    pose[2] -= (masa-m_antes)*9.80665/(12*float(contacto.findtext("rigidez_punto")))
    robot.find("pose").text = numeros(pose)
    guardar(sdf,salida/"js6300_m17.sdf")
    config["contacto_orugas"].update(masa=masa,inercia_z=tensor[2,2])
    instrumento.update(xyz_m=xyz.tolist(), perdida_desde_s=44. if caso=="perdida" else None)
    config.update(mundo="js6300_m17.sdf", origen_urdf="aether_js6300_m17.urdf",
                  variante=caso, masa_compuesta_kg=masa, centro_m=centro.tolist(),
                  inercia_kg_m2=tensor.tolist(), instrumento=instrumento,
                  montaje_dosimetro={**config["montaje_dosimetro"],"xyz_m":xyz.tolist(),
                                     "envolvente_m":[.093,.020,.020],"masa_kg":masa_inst,
                                     "modelo":datos["modelo"],"sha256_cad":datos["sha256_cad"]})
    (salida/"parametros.json").write_text(json.dumps(config,ensure_ascii=False,indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("origen",type=Path)
    p.add_argument("salida",type=Path)
    p.add_argument("--caso",choices=("nominal","perdida"),required=True)
    p.add_argument("--montaje",type=Path,default=MONTAJE)
    p.add_argument("--instrumento",type=Path,default=INSTRUMENTO)
    a=p.parse_args()
    preparar(a.origen.resolve(),a.salida.resolve(),a.caso,a.montaje.resolve(),a.instrumento.resolve())
