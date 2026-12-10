"""Genera mundos de Gazebo con obstáculos de prueba sobre la planta JS6300 M18."""

import argparse
from hashlib import sha256
import json
from math import hypot, isclose, isfinite
from os.path import relpath
from pathlib import Path
from xml.etree import ElementTree as ET


CASOS = {
    # Centro (X, Y) y lado transversal del obstáculo, en metros.
    "obstaculo_simple": (175., ((.32, 6.15, .56),)),
    "obstaculos_alternos": (190., ((.32, 5.85, .56), (1.18, 8.12, .56))),
    "bloqueo_total": (26., ((.75, 8.7, 1.46),)),
}
PROFUNDIDAD = .56
ALTURA = .60
FALLOS_INSTRUMENTALES = (
    "perdida_desde_s", "perdida_hasta_s", "saturacion_desde_s", "saturacion_entrada_Sv_h",
)


def huella(archivo):
    return sha256(archivo.read_bytes()).hexdigest()


def vectores(elemento, etiqueta, defecto=None):
    return tuple(float(campo) for campo in elemento.findtext(etiqueta, default=defecto).split())


def caja_sdf(modelo, colision):
    pose = vectores(modelo, "pose", "0 0 0 0 0 0")
    local = vectores(colision, "pose", "0 0 0 0 0 0")
    if any(pose[3:]) or any(local[3:]):
        raise ValueError(f"La caja {modelo.get('name')} requiere ejes mundiales alineados.")
    tamano = vectores(colision, "geometry/box/size")
    centro = tuple(a + b for a, b in zip(pose[:3], local[:3]))
    return limites(centro, tamano)


def limites(centro, tamano):
    inferior = tuple(c - d / 2 for c, d in zip(centro, tamano))
    superior = tuple(c + d / 2 for c, d in zip(centro, tamano))
    return inferior, superior


def muro_laberinto(mundo, directorio):
    modelo = mundo.find("model[@name='muro_laberinto_ala_oeste']")
    pose = vectores(modelo, "pose")
    colision = modelo.find("link/collision")
    malla = colision.find("geometry/mesh")
    escala = vectores(malla, "scale", "1 1 1")
    if vectores(colision, "pose", "0 0 0 0 0 0") != (0,) * 6 or any(pose[3:]):
        raise ValueError("La pared de referencia del laberinto debe conservar su marco M18.")
    ruta = directorio / malla.findtext("uri")
    vertices = []
    for linea in ruta.read_text(encoding="ascii").splitlines():
        campos = linea.split()
        if campos and campos[0] == "vertex":
            vertices.append(tuple(o + s * float(p) for o, s, p in zip(pose, escala, campos[1:])))
    if not vertices or len(vertices) % 3:
        raise ValueError("La malla STL de la pared no contiene triángulos completos.")
    aristas = []
    for a, b, c in zip(vertices[::3], vertices[1::3], vertices[2::3]):
        aristas.extend(((a, b), (b, c), (c, a)))
    return aristas


def cara_este(aristas, y):
    """Obtiene la cara del muro interior vista desde la galería oeste."""
    cortes = []
    for (x1, y1, _), (x2, y2, _) in aristas:
        if min(y1, y2) <= y <= max(y1, y2):
            if y1 == y2:
                cortes.extend((x1, x2))
            else:
                cortes.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
    if not cortes:
        raise ValueError(f"No se encontró la cara interior a Y = {y:g} m.")
    return min(cortes)


def radio_base(mundo):
    enlace = mundo.find("model[@name='aether']/link[@name='base_link']")
    protecciones = [caja_sdf(enlace, enlace.find(f"collision[@name='proteccion_{lado}']"))
                   for lado in ("izquierda", "derecha")]
    semiejes = [max(abs(extremo[eje]) for caja in protecciones for extremo in caja) for eje in range(2)]
    return hypot(*semiejes), 2 * semiejes[1]


def crear_caja(mundo, nombre, centro, tamano, color):
    modelo = ET.SubElement(mundo, "model", name=nombre)
    ET.SubElement(modelo, "static").text = "true"
    ET.SubElement(modelo, "pose").text = " ".join(f"{n:.10g}" for n in (*centro, 0, 0, 0))
    enlace = ET.SubElement(modelo, "link", name="cuerpo")
    for clase in ("collision", "visual"):
        objeto = ET.SubElement(enlace, clase, name=clase)
        caja = ET.SubElement(ET.SubElement(objeto, "geometry"), "box")
        ET.SubElement(caja, "size").text = " ".join(f"{n:.10g}" for n in tamano)
        if clase == "visual":
            material = ET.SubElement(objeto, "material")
            ET.SubElement(material, "ambient").text = color
            ET.SubElement(material, "diffuse").text = color


def recursos_relativos(arbol, archivo, salida):
    for tag, atributo in (("uri", None), ("mesh", "filename")):
        for elemento in arbol.iter(tag):
            ruta = elemento.get(atributo) if atributo else elemento.text
            if ruta is None:
                continue
            destino = relpath((archivo.parent / ruta).resolve(strict=True), salida)
            if atributo:
                elemento.set(atributo, destino)
            else:
                elemento.text = destino


def preparar(origen, salida, caso, horizonte=None, presupuesto=None):
    origen, salida = origen.resolve(), salida.resolve()
    if salida == origen:
        raise ValueError("Indique un directorio de ensayo distinto del estudio M18.")
    cfg = json.loads((origen / "parametros.json").read_text(encoding="utf-8"))
    sdf = origen / cfg["mundo"]
    urdf = origen / cfg["origen_urdf"]
    hash_sdf = huella(sdf)
    if hash_sdf != cfg.get("m18", {}).get("sha256_sdf_ejecucion"):
        raise ValueError("El SDF de origen no coincide con la planta documentada de M18.")
    arbol = ET.parse(sdf)
    robot = ET.parse(urdf)
    mundo = arbol.find("world")
    aristas = muro_laberinto(mundo, origen)
    pared = mundo.find("model[@name='muro_oeste']")
    p0, p1 = caja_sdf(pared, pared.find("link/collision"))
    piso = mundo.find("model[@name='losa_1']")
    l0, l1 = caja_sdf(piso, piso.find("link/collision"))
    radio, ancho_robot = radio_base(mundo)
    x_nominal = cfg["puntos"][0][0]
    horizonte_caso, posiciones = CASOS[caso]
    obstaculos = []

    for i, (x, y, ancho) in enumerate(posiciones, 1):
        nombre = f"m20_obstaculo_{i}"
        centro = (x, y, l1[2] + ALTURA / 2)
        tamano = (ancho, PROFUNDIDAD, ALTURA)
        minimo, maximo = limites(centro, tamano)
        x_este = min(cara_este(aristas, corte) for corte in (minimo[1], y, maximo[1]))
        x_oeste = p1[0]
        if not (p0[1] <= minimo[1] and maximo[1] <= p1[1] and
                all(l0[eje] <= minimo[eje] < maximo[eje] <= l1[eje] for eje in (0, 1)) and
                x_oeste <= minimo[0] < maximo[0] <= x_este):
            raise ValueError(f"{nombre} no cabe en la galería y la losa de referencia.")
        if not minimo[0] < x_nominal + ancho_robot / 2 or not maximo[0] > x_nominal - ancho_robot / 2:
            raise ValueError(f"{nombre} no invade el barrido recto de la base por el corredor.")
        pasos = {"oeste": round(minimo[0] - x_oeste, 9), "este": round(x_este - maximo[0], 9)}
        if caso == "bloqueo_total" and max(pasos.values()) >= ancho_robot:
            raise ValueError("El caso de bloqueo deja un hueco físicamente transitable.")
        if caso != "bloqueo_total" and max(pasos.values()) <= 2 * radio:
            raise ValueError("El caso transitable no deja paso al disco circunscrito de la base.")
        color = ".69 .31 .14 1" if i == 1 else ".39 .48 .64 1"
        crear_caja(mundo, nombre, centro, tamano, color)
        obstaculos.append({
            "id": nombre, "centro_m": centro, "dimensiones_m": tamano,
            "min_m": minimo, "max_m": maximo,
            "galeria_x_m": [x_oeste, x_este], "pasos_laterales_m": pasos,
        })

    if not isclose(l1[2], 0., abs_tol=1e-9):
        raise ValueError("El nivel de referencia de la losa M18 debe ser Z = 0.")
    mundo.set("name", "js6300_m20")
    recursos_relativos(arbol, sdf, salida)
    recursos_relativos(robot, urdf, salida)
    for campo in FALLOS_INSTRUMENTALES:
        cfg["instrumento"].pop(campo, None)
    if presupuesto is not None:
        cfg["dosis"]["presupuesto_Gy"]["camara"] = presupuesto
    cfg.update(variante=caso, horizonte_s=horizonte_caso if horizonte is None else horizonte,
               mundo="js6300_m20.sdf", origen_urdf="aether_js6300_m20.urdf")
    salida.mkdir(parents=True, exist_ok=True)
    for xml, nombre in ((arbol, cfg["mundo"]), (robot, cfg["origen_urdf"])):
        ET.indent(xml)
        xml.write(salida / nombre, encoding="utf-8", xml_declaration=True)
    cfg["m20"] = {
        "caso": caso, "sha256_sdf_m18": hash_sdf, "sha256_urdf_m18": huella(urdf),
        "sha256_sdf_ejecucion": huella(salida / cfg["mundo"]),
        "radio_circunscrito_base_m": radio, "ancho_base_m": ancho_robot,
        "z_losa_m": l1[2], "obstaculos": obstaculos,
        "uso_obstaculos": "Verdad geométrica para comprobar el ensayo después de ejecutarlo.",
    }
    (salida / "parametros.json").write_text(json.dumps(cfg, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def positivo(texto):
    valor = float(texto)
    if not isfinite(valor) or valor <= 0:
        raise argparse.ArgumentTypeError("Se requiere un valor positivo y finito.")
    return valor


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("origen", type=Path, help="Estudio M18 con SDF, URDF y parámetros de origen.")
    parser.add_argument("salida", type=Path, help="Directorio del nuevo caso.")
    parser.add_argument("--caso", required=True, choices=CASOS)
    parser.add_argument("--horizonte", type=positivo)
    parser.add_argument("--presupuesto-camara", type=positivo)
    args = parser.parse_args()
    preparar(args.origen, args.salida, args.caso, args.horizonte, args.presupuesto_camara)
