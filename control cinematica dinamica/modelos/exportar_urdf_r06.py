"""Exporta árbol 6R, sólidos visuales e inercias de la revisión CAD."""
import argparse
from collections import defaultdict
from hashlib import file_digest
import json
from math import radians
from pathlib import Path
import struct
import sys
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "cad/orugas6r"))

from conjunto import app, CONFIG, HUELLA_CONFIG, guardar_json
import MeshPart

from sensores_r05 import CAMARA_X, CAMARA_Z, LIDAR_X, LIDAR_Z, PITCH_CAMARA


def huella(archivo):
    with archivo.open("rb") as entrada:
        return file_digest(entrada, "sha256").hexdigest()


def valores(serie):
    return " ".join(f"{v:.14g}" for v in serie)


def origen(elemento, xyz, angulos=(0, 0, 0)):
    ET.SubElement(elemento, "origin", xyz=valores(xyz), rpy=valores(angulos))


def inercia(link, cuerpo):
    nodo = ET.SubElement(link, "inertial")
    origen(nodo, cuerpo["com"])
    ET.SubElement(nodo, "mass", value=valores([cuerpo["masa"]]))
    tensor = cuerpo["inercia"]
    indices = {"ixx": (0, 0), "iyy": (1, 1), "izz": (2, 2),
               "ixy": (0, 1), "ixz": (0, 2), "iyz": (1, 2)}
    ET.SubElement(nodo, "inertia", {k: valores([tensor[i][j]]) for k, (i, j) in indices.items()})


def junta(raiz, nombre, padre, hijo, xyz, *, eje=None, limites=None, rpy=(0, 0, 0)):
    nodo = ET.SubElement(raiz, "joint", name=nombre, type="fixed" if eje is None else "revolute")
    ET.SubElement(nodo, "parent", link=padre)
    ET.SubElement(nodo, "child", link=hijo)
    origen(nodo, xyz, rpy)
    if eje is not None:
        ET.SubElement(nodo, "axis", xyz=valores(eje))
        inferior, superior, par, velocidad = limites
        ET.SubElement(nodo, "limit", lower=valores([inferior]), upper=valores([superior]),
                      effort=valores([par]), velocity=valores([velocidad]))


def escribir_malla(ruta, formas, tolerancia):
    contador = 0
    with ruta.open("wb") as archivo:
        archivo.write(b"AETHER CAD | metres".ljust(80, b" "))
        archivo.write(struct.pack("<I", 0))
        for forma in formas:
            malla = MeshPart.meshFromShape(Shape=forma, LinearDeflection=tolerancia,
                                          AngularDeflection=.40, Relative=False)
            for faceta in malla.Facets:
                normal = tuple(faceta.Normal)
                vertices = [v / 1000 for p in faceta.Points for v in p]
                archivo.write(struct.pack("<12fH", *normal, *vertices, 0))
                contador += 1
        archivo.seek(80)
        archivo.write(struct.pack("<I", contador))
    if not contador:
        raise ValueError(f"Malla vacía: {ruta.name}")
    return contador


def exportar(salida, tolerancia, serie="R06"):
    sufijo = serie.lower()
    cad = salida / f"AETHER-{serie}.FCStd"
    fisico = salida / f"propiedades_{sufijo}.json"
    datos = json.loads(fisico.read_text(encoding="utf-8"))
    if CONFIG["revision"] != datos["revision"] or datos["configuracion_sha256"] != HUELLA_CONFIG:
        raise ValueError("Configura el exportador con la instantánea del CAD.")
    carpeta = salida / "urdf"
    mallas = carpeta / "meshes"
    mallas.mkdir(parents=True, exist_ok=True)
    raiz = ET.Element("robot", name=f"aether_{sufijo}")
    ET.SubElement(raiz, "link", name="world")
    nombres = {"Base": "base_link", "Carga": "portacarga"}
    nombres.update({j["nombre"]: j["nombre"].lower() for j in datos["juntas"]})
    grupos = {"Casco": "Base", "Equipos": "Base", "OrugaI": "Base", "OrugaD": "Base",
              "ApoyoI": "Base", "ApoyoD": "Base", "Dedo1": "Brida", "Dedo2": "Brida"}
    referencias = {"TG01I": "OEMTraccionI", "TG01D": "OEMTraccionD", "SU05": "OEMPedestal",
                   "AR18": "OEMJ4", "AR21": "OEMJ5", "AR25": "OEMJ6"}
    doc = app.openDocument(str(cad))
    por_color = defaultdict(lambda: defaultdict(list))
    try:
        for grupo in doc.Objects:
            clave = grupos.get(grupo.Name, grupo.Name)
            if grupo.TypeId != "App::Part" or clave not in nombres:
                continue
            transformar = doc.getObject(clave).getGlobalPlacement().inverse() * grupo.getGlobalPlacement()
            for objeto in grupo.Group:
                if "Codigo" not in objeto.PropertiesList:
                    continue
                visual = doc.getObject(referencias.get(objeto.Name, "")) or objeto
                forma = visual.Shape.copy()
                forma.Placement = transformar * forma.Placement
                color = tuple(round(v, 3) for v in objeto.ColorCAD[:3])
                por_color[clave][color].append(forma)

        manifest = {}
        for clave, cuerpo in datos["cuerpos"].items():
            nombre = nombres[clave]
            link = ET.SubElement(raiz, "link", name=nombre)
            inercia(link, cuerpo)
            for i, (color, formas) in enumerate(sorted(por_color[clave].items())):
                malla = (mallas / f"{nombre}_{i+1:02d}.stl").resolve()
                manifest[malla.name] = escribir_malla(malla, formas, tolerancia)
                visual = ET.SubElement(link, "visual", name=malla.stem)
                geo = ET.SubElement(visual, "geometry")
                ET.SubElement(geo, "mesh", filename=f"meshes/{malla.name}")
                material = ET.SubElement(visual, "material", name=malla.stem)
                ET.SubElement(material, "color", rgba=valores((*color, 1)))
                if i == 0:
                    print(f"Mallas {nombre}", flush=True)
    finally:
        app.closeDocument(doc.Name)

    junta(raiz, "anclaje", "world", "base_link", (0, 0, 0))
    padre = "base_link"
    for i, (fisica, rango, par) in enumerate(zip(datos["juntas"], CONFIG["limites_deg"],
                                                  CONFIG["dimensionamiento"]["pares_catalogo_Nm"]), 1):
        hijo = nombres[fisica["nombre"]]
        limites = (*map(radians, rango), par, CONFIG["velocidad_articular_r05_rad_s"])
        junta(raiz, f"j{i}", padre, hijo, fisica["desplazamiento_m"], eje=fisica["eje"], limites=limites)
        padre = hijo
    fijos = [
        ("tool0", "brida", (datos["tcp_m"], 0, 0), (0, 0, 0)),
        ("lidar_link", "base_link", (LIDAR_X/1000, 0, (LIDAR_Z+59)/1000), (0, 0, 0)),
        ("camera_link", "base_link", (CAMARA_X/1000, 0, CAMARA_Z/1000), (0, radians(PITCH_CAMARA), 0)),
    ]
    for nombre, padre, xyz, rpy in fijos:
        ET.SubElement(raiz, "link", name=nombre)
        junta(raiz, f"fijo_{nombre}", padre, nombre, xyz, rpy=rpy)
    junta(raiz, "acople_carga", "tool0", "portacarga", (0, 0, 0))

    ET.indent(raiz)
    archivo_urdf = carpeta / f"aether_{sufijo}.urdf"
    ET.ElementTree(raiz).write(archivo_urdf, encoding="utf-8", xml_declaration=True)
    guardar_json(carpeta / f"urdf_parametros_{sufijo}.json", dict(
        revision=datos["revision"], sha256_cad=huella(cad), sha256_propiedades=huella(fisico),
        sha256_urdf=huella(archivo_urdf),
        configuracion_sha256=HUELLA_CONFIG, unidades_malla="m", teselacion_mm=tolerancia,
        triangulos_por_malla=manifest, juntas=[f"j{i}" for i in range(1, 7)],
        estiba_rad=[radians(q) for q in CONFIG["estiba_deg"]], masa_kg=sum(c["masa"] for c in datos["cuerpos"].values()),
        apertura_mm=CONFIG["apertura_pinza_mm"], velocidad_articular_rad_s=CONFIG["velocidad_articular_r05_rad_s"],
        cobertura="Base anclada en estiba de los apoyos; pinza cerrada con carga.",
    ))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida", type=Path)
    p.add_argument("--serie", choices=("R06", "R07"), default="R06")
    p.add_argument("--teselacion-mm", type=float, default=.85)
    args = p.parse_args()
    if args.teselacion_mm <= 0:
        p.error("La tolerancia de teselación debe ser positiva.")
    exportar(args.salida.resolve(), args.teselacion_mm, args.serie)
