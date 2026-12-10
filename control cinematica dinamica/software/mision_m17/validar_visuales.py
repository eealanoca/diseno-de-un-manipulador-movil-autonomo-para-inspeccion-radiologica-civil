"""Coteja la revisión de mallas con el SDF de la corrida antes de eliminar duplicados."""

import argparse
import hashlib
import json
from math import cos, sin, tan
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


def sha(datos):
    return hashlib.sha256(datos).hexdigest()


def vector(texto):
    return np.fromstring(texto, sep=" ")


def validar(carpeta):
    previo = carpeta / "js6300_m17_sdf_ejecutado_previo_visual.sdf"
    final = carpeta / "js6300_m17.sdf"
    arbol_previo = ET.parse(previo)
    arbol_final = ET.parse(final)
    base = "world/model[@name='aether']/link[@name='base_link']"
    sensores = arbol_final.find(base)
    lidar = sensores.find("sensor[@name='lidar']")
    p_lidar = vector(lidar.findtext("pose"))
    assert np.all(p_lidar[3:] == 0) and abs(float(lidar.findtext(
        "lidar/scan/horizontal/max_angle"))) < np.pi/2
    assert float(lidar.findtext("lidar/scan/horizontal/min_angle")) > -np.pi/2
    assert lidar.find("lidar/scan/vertical") is None
    min_lidar = float(lidar.findtext("lidar/range/min"))
    cam = sensores.find("sensor[@name='camera']")
    pose = vector(cam.findtext("pose"))
    assert pose[3] == pose[5] == 0
    near = float(cam.findtext("camera/clip/near"))
    h = int(cam.findtext("camera/image/height"))
    w = int(cam.findtext("camera/image/width"))
    fov = float(cam.findtext("camera/horizontal_fov"))
    x_min = pose[0]+near*(cos(pose[4])-abs(sin(pose[4]))*tan(fov/2)*h/w)

    b_previo=arbol_previo.find(base)
    b_final=arbol_final.find(base)
    finales = {v.get("name"):ET.tostring(v) for v in b_final.findall("visual")}
    max_x = -np.inf
    radio_lidar = 0.
    eliminadas = 0
    formato = np.dtype([("normal","<f4",(3,)),("vertices","<f4",(3,3)),("attr","<u2")])
    for vis in b_previo.findall("visual"):
        ident = vis.get("name")
        if ident in finales:
            assert ET.tostring(vis)==finales.pop(ident), ident
            continue
        assert np.all(vector(vis.findtext("pose"))==0), ident
        geometria = vis.findtext("geometry/mesh/uri")
        caras = np.memmap((carpeta/geometria).resolve(strict=True),offset=84,mode="r",
                          dtype=formato)["vertices"]
        max_x = max(max_x, float(caras[...,0].max()))
        # Sólo caras que podrían intersectar el plano láser delante del origen.
        candidatas = ((caras[...,2].min(1) <= p_lidar[2])
                       & (caras[...,2].max(1) >= p_lidar[2])
                       & (caras[...,0].max(1) >= p_lidar[0]))
        if candidatas.any():
            # La norma máxima de los vértices acota el resto de cada cara triangular.
            radio = np.linalg.norm(caras[candidatas,:,:2]-p_lidar[:2],axis=-1)
            radio_lidar=max(radio_lidar,float(radio.max()))
        eliminadas += 1
        b_previo.remove(vis)
    assert not finales
    ET.indent(arbol_previo)
    ET.indent(arbol_final)
    antes = ET.tostring(arbol_previo.getroot())
    despues = ET.tostring(arbol_final.getroot())
    assert antes == despues
    assert max_x < x_min and radio_lidar < min_lidar
    return {
        "mallas_preexistentes_suprimidas": eliminadas,
        "sha256_sdf_previo": sha(previo.read_bytes()),
        "sha256_sdf_final": sha(final.read_bytes()),
        "sha256_sdf_revisado_sin_mallas_suprimidas": sha(despues),
        "solo_visual": True,
        "camara_min_x_visible_m": x_min,
        "mallas_suprimidas_max_x_m": max_x,
        "lidar_rango_min_m": min_lidar,
        "mallas_suprimidas_max_radio_lidar_m": radio_lidar,
    }


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("casos",type=Path,nargs="+")
    for carpeta in p.parse_args().casos:
        res = validar(carpeta)
        print(carpeta.name,res)
        (carpeta/"revision_visuales.json").write_text(json.dumps(res,indent=2)+"\n")
