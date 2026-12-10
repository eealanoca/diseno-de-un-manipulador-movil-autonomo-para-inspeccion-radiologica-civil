"""Reconstrucción de estados del brazo sobre la geometría original de AETHER."""

from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial.transform import Rotation

M21 = Path(__file__).resolve().parents[1] / "mision_m21"
sys.path.insert(0, str(M21))
from decision_3d import (
    CARAS_CAJA, VERTICES_CAJA, Camara, agrupar_caras, dibujar_caras, malla_stl,
)
from reproduccion import NOTA, SECUNDARIO, etiqueta


def vector(nodo, atributo, defecto):
    return np.fromstring(nodo.get(atributo, defecto), sep=" ")


def transformar(caras, matriz):
    return caras @ matriz[:3, :3].T + matriz[:3, 3]


def matriz_origen(nodo):
    matriz = np.eye(4)
    origen = nodo.find("origin")
    if origen is not None:
        matriz[:3, 3] = vector(origen, "xyz", "0 0 0")
        matriz[:3, :3] = Rotation.from_euler("xyz", vector(origen, "rpy", "0 0 0")).as_matrix()
    return matriz


def caras_visuales(visual, raiz):
    geometria = visual.find("geometry")
    malla = geometria.find("mesh")
    if malla is not None:
        ruta = (raiz / malla.attrib["filename"]).resolve(strict=True)
        caras = malla_stl(ruta, 180) * vector(malla, "scale", "1 1 1")
        return transformar(caras, matriz_origen(visual))
    caja = geometria.find("box")
    if caja is not None:
        caras = (VERTICES_CAJA * vector(caja, "size", "1 1 1"))[CARAS_CAJA]
        return transformar(caras, matriz_origen(visual))
    cilindro = geometria.find("cylinder")
    if cilindro is None:
        return ()
    angulo = np.linspace(0., 2. * np.pi, 17)[:-1]
    r = float(cilindro.get("radius"))
    h = float(cilindro.get("length"))
    xy = r * np.column_stack((np.cos(angulo), np.sin(angulo)))
    abajo = np.column_stack((xy, np.full(len(xy), -.5 * h)))
    arriba = abajo + (0., 0., h)
    lados = np.stack((abajo, np.roll(abajo, -1, axis=0), np.roll(arriba, -1, axis=0), arriba), axis=1)
    matriz = matriz_origen(visual)
    return [*transformar(lados, matriz), transformar(arriba, matriz), transformar(abajo[::-1], matriz)]


def colores(caras, rgb):
    normales = np.cross(caras[:, 1] - caras[:, 0], caras[:, 2] - caras[:, 0])
    modulo = np.maximum(np.linalg.norm(normales, axis=1), 1.e-10)
    luz = np.array([.34, -.47, .81])
    brillo = .66 + .38 * np.abs(normales @ luz / modulo)
    return tuple(tuple(c) for c in np.uint8((brillo[:, None] * rgb).clip(0, 255)))


def caja(centro, medidas, rgb, rpy=(0., 0., 0.)):
    caras = (VERTICES_CAJA * medidas)[CARAS_CAJA]
    caras = caras @ Rotation.from_euler("xyz", rpy).as_matrix().T + centro
    return caras, colores(caras, rgb), (False,) * len(caras)


class CamaraBrazo(Camara):
    def __init__(self, objetivo, ojo, ancho, alto):
        self.ojo = ojo
        frente = objetivo - ojo
        frente /= np.linalg.norm(frente)
        derecha = np.cross(frente, (0., 0., 1.))
        derecha /= np.linalg.norm(derecha)
        self.vista = np.stack((derecha, -np.cross(derecha, frente), frente), axis=1)
        self.focal = .5 * alto / np.tan(np.deg2rad(24.))
        self.centro = np.array([ancho * .50, alto * .50])
        self.dimensiones = np.array([ancho, alto])


def flecha_3d(dibujo, camara, puntos, color, grosor=3):
    proyeccion, z = camara.proyectar(np.asarray(puntos))
    if np.all(z > .12):
        dibujo.line([tuple(p) for p in proyeccion], fill=color, width=grosor)
        return tuple(proyeccion[-1])
    return None


class EscenaBrazo:
    def __init__(self, urdf, escena, muestra_inicial, muestra_final, ancho=1195, alto=692):
        modelo = ET.parse(urdf).getroot()
        self.dimension_objeto = np.asarray(escena["objeto_dimensiones_m"])
        self.soportes = []
        self.lastre = []
        self.marcas = []
        for i, soporte in enumerate(escena["soportes"]):
            centro = np.asarray(soporte["centro_m"])
            medidas = np.asarray(soporte["dimensiones_m"])
            rumbo = float(soporte.get("yaw_rad", 0.))
            color = (104., 133., 151.) if i == 0 else (91., 135., 132.)
            self.soportes.append(caja(centro, medidas, color, (0., 0., rumbo)))
            etiqueta_piso = "Toma" if soporte.get("nombre", "toma") == "toma" else "Entrega"
            frente = .095 * np.array([-np.sin(rumbo), np.cos(rumbo), 0.])
            punto = centro + frente
            punto[2] = .105
            self.marcas.append((etiqueta_piso, punto))
        lastre = modelo.find("./link[@name='portacarga']/visual[@name='lastre']/geometry/box")
        if lastre is not None and "carga_en_estiba_xyz_m" in escena:
            self.lastre.append(caja(escena["carga_en_estiba_xyz_m"],
                                      vector(lastre, "size", "0.08 0.12 0.06"), (144., 106., 72.),
                                      escena["carga_en_estiba_rpy_rad"]))

        self.juntas, self.visuales = [], []
        vistos = {"base_link"}
        pendientes = list(modelo.findall("joint"))
        while True:
            accesibles = [n for n in pendientes if n.find("parent").get("link") in vistos]
            if not accesibles:
                break
            for nodo in accesibles:
                pendientes.remove(nodo)
                nombre = nodo.get("name")
                padre = nodo.find("parent").get("link")
                hijo = nodo.find("child").get("link")
                eje = nodo.find("axis")
                self.juntas.append((nombre, padre, hijo, matriz_origen(nodo),
                                    None if eje is None else vector(eje, "xyz", "1 0 0")))
                vistos.add(hijo)

        for enlace in modelo.findall("link"):
            nombre = enlace.get("name")
            if nombre not in vistos or nombre == "portacarga":
                continue
            datos = []
            for visual in enlace.findall("visual"):
                color = visual.find("material/color")
                rgb = vector(color, "rgba", ".43 .54 .60 1")[:3] if color is not None else (.43, .54, .60)
                for cara in caras_visuales(visual, urdf.parent):
                    datos.append((cara, tuple(np.asarray(rgb) * 255.), False))
            if datos:
                self.visuales.append((nombre, agrupar_caras(datos)))

        posicion = np.array([muestra_inicial[k] for k in ("x_base_m", "y_base_m", "z_base_m")])
        inicio = objeto(muestra_inicial)
        final = objeto(muestra_final)
        yaw = muestra_inicial["yaw_base_rad"]
        eje = np.array([np.cos(yaw), np.sin(yaw), 0.])
        transversal = np.array([-eje[1], eje[0], 0.])
        objetivo = .47 * posicion + .53 * (inicio + final) / 2.
        objetivo[2] = .41
        ojo = objetivo - .44 * eje + 1.95 * transversal + (0., 0., 1.09)
        self.camara = CamaraBrazo(objetivo, ojo, ancho, alto)
        self.centro_piso = posicion.copy()
        self.centro_piso[2] = min(posicion[2], 0.) - .022
        self.piso = caja(self.centro_piso, (4.2, 4.2, .03), (211., 224., 232.))

    def poses(self, fila):
        base = np.eye(4)
        base[:3, 3] = [fila[k] for k in ("x_base_m", "y_base_m", "z_base_m")]
        base[:3, :3] = Rotation.from_euler("xyz", (fila.get("roll_base_rad", 0.),
                                                   fila.get("pitch_base_rad", 0.),
                                                   fila["yaw_base_rad"])).as_matrix()
        poses = {"base_link": base}
        for nombre, padre, hijo, fija, eje in self.juntas:
            pose = poses[padre] @ fija
            if eje is not None and nombre in ("j1", "j2", "j3", "j4", "j5", "j6"):
                angulo = fila[f"q{nombre[1]}_rad"]
                pose[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(angulo * eje).as_matrix()
            poses[hijo] = pose
        return poses

    def geometria(self, fila, poses, incluir_estacion=True):
        grupos = [*self.soportes, *self.lastre] if incluir_estacion else list(self.lastre)
        for nombre, datos in self.visuales:
            pose = poses[nombre]
            for caras, rgb, bordes in datos:
                mundo = transformar(caras, pose)
                grupos.append((mundo, colores(mundo, np.asarray(rgb)), bordes))
        if incluir_estacion:
            rpy = [fila.get(f"objeto_{eje}_rad", 0.) for eje in ("roll", "pitch", "yaw")]
            color = (235., 170., 51.) if fila["agarre"] else (231., 148., 48.)
            grupos.append(caja(objeto(fila), self.dimension_objeto, color, rpy))
        return grupos

    def dibujar(self, fila, historia):
        imagen = Image.new("RGB", tuple(self.camara.dimensiones), "#dce8ee")
        dibujo = ImageDraw.Draw(imagen)
        dibujar_caras(dibujo, self.camara, [self.piso])
        for eje in (0, 1):
            for valor in np.arange(-2, 2.1, .2):
                puntos = self.centro_piso + np.zeros((2, 3))
                puntos[:, eje] += valor
                puntos[:, 1-eje] += (-2., 2.)
                puntos[:, 2] += .019
                flecha_3d(dibujo, self.camara, puntos, "#c0d2dd", 1)
        poses = self.poses(fila)
        dibujar_caras(dibujo, self.camara, self.geometria(fila, poses))
        for marca, punto in self.marcas:
            (x, y), z = self.camara.proyectar(punto)
            if z > .12:
                caja_rotulo = dibujo.textbbox((x, y), marca, font=NOTA, anchor="mm")
                x0, y0, x1, y1 = caja_rotulo
                dibujo.rounded_rectangle((x0-5, y0-3, x1+5, y1+3), 3, fill="#29465a")
                etiqueta(dibujo, (x, y), marca, NOTA, "#f5f9fb", "mm")
        if len(historia) > 1:
            posiciones = np.array([objeto(m) for m in historia])
            x, z = self.camara.proyectar(posiciones)
            if np.all(z > .12):
                dibujo.line([tuple(p) for p in x], fill="#fff4d4", width=6, joint="curve")
                dibujo.line([tuple(p) for p in x], fill="#ae5a26", width=2, joint="curve")
        proyeccion, z = self.camara.proyectar(objeto(fila))
        if z > .12:
            x, y = proyeccion
            dibujo.ellipse((x-4, y-4, x+4, y+4), fill="#f8f3e9", outline="#855327", width=2)
        origen = self.centro_piso + (-.26, -.26, .025)
        ejes_base = poses["base_link"][:3, :3].T
        for eje, letra, color in zip(ejes_base, ("X", "Y", "Z"), ("#b55039", "#47815c", "#4868a7")):
            extremo = flecha_3d(dibujo, self.camara, (origen, origen + .11 * eje), color, 3)
            if extremo:
                etiqueta(dibujo, (extremo[0], extremo[1]-3), letra, NOTA, SECUNDARIO, "ms")
        return imagen


def objeto(fila):
    return np.array([fila[k] for k in ("objeto_x_m", "objeto_y_m", "objeto_z_m")])
