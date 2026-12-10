"""Vista 3D del recorrido medido, rutas registradas y orden aplicada de AETHER."""

from functools import lru_cache
import json
from pathlib import Path
from xml.etree import ElementTree as ET

from matplotlib import colormaps
import numpy as np
from PIL import Image, ImageDraw
from scipy.interpolate import RegularGridInterpolator
from scipy.spatial.transform import Rotation
from vtkmodules.util.numpy_support import vtk_to_numpy
from vtkmodules.vtkFiltersCore import vtkQuadricDecimation
from vtkmodules.vtkIOGeometry import vtkSTLReader

from cajas_render import dibujar_cajas, dibujar_ruta_anterior


RECORRIDO = "#314c60"
RUTA = "#fcab66"
ORDEN = "#ea5b13"
ABANICO = "#0786e8"
PUNTA = "#1fc5ef"
ALTURA_CORTE_M = .67
HORIZONTE_S = 2.7
FONDO = (224, 233, 239)
PISO = np.array([179., 196., 207.])
PALETA = colormaps["cividis"]
LANCZOS = getattr(Image, "Resampling", Image).LANCZOS
CARAS_CAJA = np.array([[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4],
                       [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]])
VERTICES_CAJA = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0],
                          [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], dtype=float) - .5
LUZ = np.array([-.42, -.31, .85])


def vector(objeto, atributo, por_defecto):
    return np.fromstring(objeto.findtext(atributo, default=por_defecto), sep=" ")


def actualizar_pose(xyz, pose):
    return Rotation.from_euler("xyz", pose[3:]).apply(xyz.reshape(-1, 3)).reshape(xyz.shape) + pose[:3]


def sin_pose(objeto):
    return vector(objeto, "pose", "0 0 0 0 0 0")


@lru_cache(maxsize=128)
def malla_stl(ruta, limite):
    lector = vtkSTLReader()
    lector.SetFileName(str(ruta))
    lector.Update()
    malla = lector.GetOutput()
    if malla.GetNumberOfCells() > limite:
        simplificar = vtkQuadricDecimation()
        simplificar.SetInputData(malla)
        simplificar.SetTargetReduction(1 - limite / malla.GetNumberOfCells())
        simplificar.Update()
        malla = simplificar.GetOutput()
    conectividad = vtk_to_numpy(malla.GetPolys().GetData()).reshape(-1, 4)[:, 1:]
    return vtk_to_numpy(malla.GetPoints().GetData())[conectividad].astype(float)


def caras_elemento(elemento, raiz, limite=0):
    geo = elemento.find("geometry")
    caja = geo.find("box")
    cilindro = geo.find("cylinder")
    if caja is not None:
        return (VERTICES_CAJA * vector(caja, "size", "1 1 1"))[CARAS_CAJA]
    if cilindro is not None:
        radio, alto = (float(cilindro.findtext(a)) for a in ("radius", "length"))
        angulo = np.linspace(0., 2 * np.pi, 13)[:-1]
        xy = radio * np.stack((np.cos(angulo), np.sin(angulo)), axis=1)
        abajo = np.column_stack((xy, np.full(len(xy), -alto / 2)))
        arriba = abajo.copy()
        arriba[:, 2] = alto / 2
        lados = np.stack((abajo, np.roll(abajo, -1, axis=0),
                          np.roll(arriba, -1, axis=0), arriba), axis=1)
        return [*lados, arriba, abajo[::-1]]
    malla = geo.find("mesh")
    if malla is not None:
        ruta = (raiz / malla.findtext("uri")).resolve(strict=True)
        escala = vector(malla, "scale", "1 1 1")
        return malla_stl(ruta, max(10, limite)) * escala
    return []


def sombreado(cara, color):
    normal = np.cross(cara[1] - cara[0], cara[2] - cara[0])
    norma = np.linalg.norm(normal)
    escala = .76 + .24 * max(0., normal @ LUZ / norma) if norma > 1e-10 else .76
    return tuple(np.uint8(np.clip(escala * color, 0., 255.)))


def color_modelo(nombre, visual):
    if nombre.startswith("muro_"):
        return np.array([208., 219., 224.])
    if nombre.startswith("m20_obstaculo"):
        return np.array([217., 121., 77.])
    rgb = vector(visual, "material/diffuse", ".57 .66 .69 1")[:3]
    if nombre != "testigo_inspeccion":
        rgb = .36 + .52 * rgb
    return 255 * rgb


def cortar_muro(caras):
    nivel = np.min(caras[..., 2])
    base = caras[np.all(np.isclose(caras[..., 2], nivel), axis=1)]
    borde = {}
    for cara in base:
        for a, b in zip(cara, np.roll(cara, -1, axis=0)):
            clave = tuple(sorted((tuple(a), tuple(b))))
            borde[clave] = None if clave in borde else (a, b)
    dz = np.array([0., 0., ALTURA_CORTE_M - nivel])
    corte = [np.array([a, b, b + dz, a + dz])[::-1] for par in borde.values()
             if par is not None for a, b in (par,)]
    return [*(cara[::-1] + dz for cara in base), *corte]


def superficies(mundo, raiz):
    escena = []
    pisos = []
    for modelo in mundo.findall("model"):
        nombre = modelo.get("name")
        if nombre in {"aether", "planta", "perspectiva"} or nombre.startswith(
                ("cubierta", "monorriel_", "rodillo_fuera", "impulsion_", "extraccion_")):
            continue
        for visual in modelo.findall("link/visual"):
            caras = caras_elemento(visual, raiz, limite=160)
            pose = sin_pose(modelo)
            caras = [actualizar_pose(actualizar_pose(cara, sin_pose(visual)), pose) for cara in caras]
            if not caras or max(np.max(cara[:, 2]) for cara in caras) < -.01:
                continue
            if nombre.startswith(("losa_", "plataforma_lecho")):
                xyz = np.concatenate(caras)
                pisos.append((xyz.min(axis=0)[:2], xyz.max(axis=0)[:2]))
            elif nombre.startswith("muro_"):
                if np.min(np.concatenate(caras)[:, 2]) > ALTURA_CORTE_M:
                    continue
                if visual.find("geometry/mesh") is not None:
                    caras = cortar_muro(np.asarray(caras))
                else:
                    caras = [np.minimum(cara, [np.inf, np.inf, ALTURA_CORTE_M]) for cara in caras]
                color = color_modelo(nombre, visual)
                escena.extend((cara, sombreado(cara, color), True) for cara in caras)
            else:
                color = color_modelo(nombre, visual)
                escena.extend((cara, sombreado(cara, color), True) for cara in caras)
    return pisos, escena


@lru_cache(maxsize=4)
def robot_de_sdf(fuente):
    mundo = ET.parse(fuente).find("world")
    robot = mundo.find("model[@name='aether']/link[@name='base_link']")
    malla = []
    for visual in robot.findall("visual"):
        nombre = visual.get("name")
        if nombre.startswith("DM") and nombre not in {"DM01", "DM02", "DM61"}:
            continue
        color = 255. * vector(visual, "material/diffuse", ".45 .52 .57 1")[:3]
        caras = caras_elemento(visual, fuente.parent, limite=95)
        for cara in caras:
            local = actualizar_pose(cara, sin_pose(visual))
            malla.append((local, sombreado(local, color), False))
    # Unifica triángulos para aplicar la transformación móvil de una sola vez.
    return malla


class Camara:
    def __init__(self, posicion, aproximacion, ancho, alto):
        direccion = np.array([np.cos(aproximacion), np.sin(aproximacion), 0.])
        izquierda = np.array([-direccion[1], direccion[0], 0.])
        objetivo = posicion + 1.06 * direccion
        self.ojo = objetivo - 2.92 * direccion + 1.51 * izquierda + [0, 0, 4.02]
        frente = objetivo - self.ojo
        frente /= np.linalg.norm(frente)
        derecha = np.cross(frente, (0., 0., 1.))
        derecha /= np.linalg.norm(derecha)
        self.vista = np.stack((derecha, -np.cross(derecha, frente), frente), axis=1)
        self.focal = .5 * alto / np.tan(np.deg2rad(28.))
        self.centro = np.array([ancho * .50, alto * .46])
        self.dimensiones = np.array([ancho, alto])

    def proyectar(self, puntos):
        uvz = (np.asarray(puntos) - self.ojo) @ self.vista
        coords = self.centro + uvz[..., :2] * (self.focal / np.clip(uvz[..., 2], .12, None))[..., None]
        return coords, uvz[..., 2]

    def recorte(self, puntos, z):
        return np.all(z > .12) and np.all(puntos.min(axis=0) <= self.dimensiones) and np.all(puntos.max(axis=0) >= 0.)


def agrupar_caras(caras):
    grupos = {}
    for cara, color, borde in caras:
        grupos.setdefault(len(cara), []).append((cara, color, borde))
    return [(np.stack(caras), colores, bordes) for caras, colores, bordes in
            (zip(*grupo) for grupo in grupos.values())]


def dibujar_caras(dibujo, camara, grupos):
    visibles = []
    for caras, colores, bordes in grupos:
        puntos, prof = camara.proyectar(caras)
        en_cuadro = ((prof > .12).all(axis=1) & (puntos.min(axis=1) <= camara.dimensiones).all(axis=1)
                     & (puntos.max(axis=1) >= 0.).all(axis=1))
        profundidad = prof.mean(axis=1)
        visibles.extend((profundidad[i], puntos[i], colores[i], bordes[i]) for i in np.flatnonzero(en_cuadro))
    for _, puntos, color, borde in sorted(visibles, key=lambda f: f[0], reverse=True):
        poligono = [tuple(p) for p in puntos]
        dibujo.polygon(poligono, fill=color)
        if borde:
            linea = tuple(max(c - 19, 0) for c in color)
            dibujo.line(poligono + poligono[:1], fill=linea, width=2)


def trayectoria_movimiento(x, y, yaw, v, w, horizonte):
    tiempos = np.linspace(0., horizonte, 31)
    giro = w * tiempos / 2
    avance = v * tiempos * np.sinc(giro / np.pi)
    return np.stack((x + avance * np.cos(yaw + giro), y + avance * np.sin(yaw + giro)), axis=1)


def proyectar_xy(camara, linea, z):
    return camara.proyectar(np.column_stack((linea, np.full(len(linea), z))))


def trazo(dibujo, camara, linea, z, color, grosor, discontinua=False):
    if len(linea) < 2:
        return
    puntos, prof = proyectar_xy(camara, linea, z)
    restante = (np.isfinite(puntos).all(axis=1) & (prof > .12))
    if not discontinua and restante.all():
        dibujo.line([tuple(p) for p in puntos], fill=color, width=grosor, joint="curve")
    else:
        for i in range(len(puntos) - 1):
            if not (restante[i] and restante[i + 1]):
                continue
            a, b = puntos[i:i + 2]
            if discontinua:
                n = max(2, int(np.ceil(np.linalg.norm(b - a) / 12)))
                marcas = np.linspace(a, b, n)
                for p, q in zip(marcas[::2], marcas[1::2]):
                    dibujo.line([tuple(p), tuple(q)], fill=color, width=grosor)
            else:
                dibujo.line([tuple(a), tuple(b)], fill=color, width=grosor)


def flecha(dibujo, camara, linea, z, color, largo, ancho):
    puntos, prof = proyectar_xy(camara, linea[-2:], z)
    if np.any(prof <= .12):
        return
    anterior, punta = puntos
    d = punta - anterior
    magnitud = np.linalg.norm(d)
    if magnitud <= 1e-5:
        return
    d /= magnitud
    base = punta - d * largo
    lateral = np.array([-d[1], d[0]]) * ancho
    dibujo.polygon([tuple(punta), tuple(base + lateral), tuple(base - lateral)], fill=color)


def dibujar_decision(dibujo, camara, fila, historia):
    z = .038
    pasada = np.asarray([[float(p["x_m"]), float(p["y_m"])] if isinstance(p, dict) else p[:2] for p in historia])
    trazo(dibujo, camara, pasada, z, "#eaf5f9", 10)
    trazo(dibujo, camara, pasada, z, RECORRIDO, 6)
    for alternativa in fila.get("arcos", ()):
        tipo = alternativa["tipo"]
        color = {"consigna": RUTA, "posible": "#529cc4", "dosis": "#907339"}.get(tipo, "#86959d")
        trazo(dibujo, camara, np.asarray(alternativa["xy"]), z, color, 6 if tipo == "consigna" else 3, True)

    x, y, yaw, v, w = (float(fila.get(k) or 0.) for k in ("x_m", "y_m", "yaw_rad", "v_m_s", "w_rad_s"))
    if fila.get("modo") in {"avance", "retorno"}:
        for giro in np.linspace(-.63, .63, 11):
            opcion = trayectoria_movimiento(x, y, yaw, .43, giro, HORIZONTE_S)
            trazo(dibujo, camara, opcion, z, "#caeeff", 11)
            trazo(dibujo, camara, opcion, z, ABANICO, 6)
            flecha(dibujo, camara, opcion, z, PUNTA, 17, 7)

    if abs(v) >= .02:
        activa = trayectoria_movimiento(x, y, yaw, v, w, HORIZONTE_S)
    elif abs(w) >= .03:
        angulo = np.linspace(yaw, yaw + np.clip(w * HORIZONTE_S, -1.9, 1.9), 31)
        activa = np.column_stack((x + .42 * np.cos(angulo), y + .42 * np.sin(angulo)))
    else:
        angulo = np.linspace(0, 2 * np.pi, 45)
        detenida = np.column_stack((x + .36 * np.cos(angulo), y + .36 * np.sin(angulo)))
        trazo(dibujo, camara, detenida, z, ORDEN, 7)
        return
    trazo(dibujo, camara, activa, z, "#fff9f0", 16)
    trazo(dibujo, camara, activa, z, ORDEN, 9)
    flecha(dibujo, camara, activa, z, ORDEN, 30, 13)


@lru_cache(maxsize=2)
def campo_m12(path):
    with np.load(path) as archivo:
        return RegularGridInterpolator(tuple(archivo[k] for k in ("x_m", "y_m", "z_m")),
                                       archivo["log_visual"], bounds_error=False, fill_value=np.nan)


def colores_radiacion(tasa):
    nivel = np.clip(np.nan_to_num((tasa - 1.) / 3.), 0., 1.)
    rgb = PALETA(nivel)[:, :3] * 255.
    # Sitúa la capa radiológica en el piso como representación de la muestra a 0,80 m.
    opacidad = np.where(np.isfinite(tasa), np.clip(tasa, 0, 1) * .73, 0.)
    return np.uint8(PISO + (rgb - PISO) * opacidad[:, None])


def suelo_radiologico(pisos, campo):
    paso = .19
    centros = np.column_stack([e.ravel() for e in np.meshgrid(np.arange(-1., 14.2, paso),
                                                               np.arange(-1., 13.6, paso))])
    mascara = np.zeros(len(centros), dtype=bool)
    for minimo, maximo in pisos:
        mascara |= np.all((centros >= minimo) & (centros <= maximo), axis=1)
    centros = centros[mascara]
    tasa = campo(np.column_stack((centros, np.full(len(centros), .80))))
    colores = colores_radiacion(tasa)
    cuadrado = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]]) * paso / 2
    caras = centros[:, None] + cuadrado
    caras = np.concatenate((caras, np.full((*caras.shape[:2], 1), .006)), axis=-1)
    return caras, colores


class DecisionView:
    """Genera una perspectiva móvil de las mallas del mundo y el robot de Gazebo."""

    def __init__(self, case_dir: Path):
        carpeta = Path(case_dir)
        cfg = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
        sdf = (carpeta / cfg["mundo"]).resolve()
        mundo = ET.parse(sdf).find("world")
        pisos, escena = superficies(mundo, sdf.parent)
        self.escena = agrupar_caras(escena)
        self.robot = agrupar_caras(robot_de_sdf(sdf))
        campo = Path(__file__).resolve().parents[2] / "estudios/js6300_m12/campo_visual.npz"
        self.suelo, self.colores = suelo_radiologico(pisos, campo_m12(campo))

    def render(self, row: dict, history: list, width: int, height: int) -> Image.Image:
        escala = 2
        ancho, alto = width * escala, height * escala
        imagen = Image.new("RGB", (ancho, alto), FONDO)
        dibujo = ImageDraw.Draw(imagen)
        x, y, yaw = (float(row[k]) for k in ("x_m", "y_m", "yaw_rad"))
        z = float(row.get("z_m") or 0.)
        camara = Camara(np.array([x, y, 0.]), yaw, ancho, alto)
        puntos, prof = camara.proyectar(self.suelo)
        en_cuadro = ((prof > .12).all(axis=1) & (puntos.min(axis=1) <= [ancho, alto]).all(axis=1)
                    & (puntos.max(axis=1) >= 0.).all(axis=1))
        for piso, color in zip(puntos[en_cuadro], self.colores[en_cuadro]):
            dibujo.polygon([tuple(p) for p in piso], fill=tuple(color))
        if row.get("evento"):
            dibujar_ruta_anterior(dibujo, camara.proyectar, row["evento"]["ruta_anterior"], escala=2.)
        dibujar_decision(dibujo, camara, row, history)
        pose = np.array([x, y, z, 0., 0., yaw])
        moviles = [(actualizar_pose(caras, pose), colores, bordes) for caras, colores, bordes in self.robot]
        dibujar_caras(dibujo, camara, [*self.escena, *moviles])
        if row.get("cajas"):
            dibujar_cajas(dibujo, camara.proyectar, row["cajas"], escala=2., reservas=((24, 28, 698, 160),) if row.get("evento") else ())
        return imagen.resize((width, height), LANCZOS)
