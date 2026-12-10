"""Superposiciones de obstáculos y rutas sobre una perspectiva 3D."""

from functools import lru_cache

import numpy as np
from PIL import ImageFont


CAJA_COLOR = "#f35fc3"
RUTA_ANTERIOR_COLOR = "#aab4bd"
CONTORNO = "#192734"
PLANO_CERCANO_M = .121
PATRON = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0],
                   [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], dtype=float)
ARISTAS = ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
           (0, 4), (1, 5), (2, 6), (3, 7))


def vertices_caja(caja):
    """Devuelve ocho vértices en orden plano inferior, plano superior."""
    if "vertices_m" in caja:
        return np.asarray(caja["vertices_m"], dtype=float)
    minimo = np.asarray(caja["min_m"], dtype=float)
    maximo = np.asarray(caja["max_m"], dtype=float)
    return minimo + PATRON * (maximo - minimo)


def segmento_visible(proyectar, extremos, tamano):
    """Recorta una arista ante la cámara y dentro del tamaño de imagen."""
    puntos, prof = proyectar(extremos)
    oculto = prof < PLANO_CERCANO_M
    if oculto.all():
        return None
    if oculto.any():
        a, b = np.flatnonzero(oculto)[0], np.flatnonzero(~oculto)[0]
        t = (PLANO_CERCANO_M - prof[a]) / (prof[b] - prof[a])
        extremos = extremos.copy()
        extremos[a] += t * (extremos[b] - extremos[a])
        puntos, _ = proyectar(extremos)
    if not np.isfinite(puntos).all():
        return None

    origen, fin = puntos
    delta = fin - origen
    inicio, final = 0., 1.
    for p, d, limite in zip(origen, delta, tamano):
        if abs(d) < 1.e-9:
            if not 0. <= p < limite:
                return None
            continue
        a, b = sorted((-p / d, (limite - 1. - p) / d))
        inicio, final = max(inicio, a), min(final, b)
    if inicio > final:
        return None
    return origen + inicio * delta, origen + final * delta


@lru_cache(maxsize=8)
def fuente_etiqueta(tamano):
    for archivo in ("Times_New_Roman_Bold.ttf", "LiberationSerif-Bold.ttf", "DejaVuSans-Bold.ttf"):
        try:
            return ImageFont.truetype(archivo, size=tamano)
        except OSError:
            continue
    return ImageFont.load_default()


def etiqueta(dibujo, pivote, texto, fuente, escala, libres, tamano):
    izq, sup, der, inf = dibujo.textbbox((0, 0), texto, font=fuente)
    margen = round(4 * escala)
    ancho, alto = der - izq + 2 * margen, inf - sup + 2 * margen
    x, y = pivote
    for dx, dy in ((0, -alto - 2 * margen), (2 * margen, 0), (-ancho - 2 * margen, 0), (0, 2 * margen)):
        bx = round(np.clip(x + dx, 2, max(2, tamano[0] - ancho - 2)))
        by = round(np.clip(y + dy, 2, max(2, tamano[1] - alto - 2)))
        rect = (bx, by, bx + ancho, by + alto)
        if any(rect[0] < b[2] and rect[2] > b[0] and rect[1] < b[3] and rect[3] > b[1] for b in libres):
            continue
        dibujo.rounded_rectangle(rect, radius=margen, fill=CONTORNO, outline=CAJA_COLOR,
                                 width=max(1, round(escala)))
        dibujo.text((bx + margen - izq, by + margen - sup), texto, font=fuente, fill="#ffffff")
        libres.append(rect)
        return


def dibujar_cajas(dibujo, proyectar, cajas, fuente=None, *, escala=1.0, reservas=()):
    """Agrega cuboides sin rellenar y sus identificadores sobre la imagen."""
    tamano = dibujo.im.size
    ocupadas = list(reservas)
    grosor = max(1, round(2 * escala))
    fuente = fuente or fuente_etiqueta(max(11, round(15 * escala)))
    etiquetas = []
    for caja in cajas:
        vertices = vertices_caja(caja)
        trazadas = []
        for a, b in ARISTAS:
            segmento = segmento_visible(proyectar, vertices[[a, b]], tamano)
            if segmento is None:
                continue
            puntos = [tuple(p) for p in segmento]
            dibujo.line(puntos, fill="#331832", width=grosor + max(2, round(2 * escala)))
            dibujo.line(puntos, fill=CAJA_COLOR, width=grosor)
            trazadas.extend(puntos)
        if trazadas:
            bajo = min(trazadas, key=lambda p: p[1])
            etiquetas.append((bajo, str(caja["id"])))
    for pivote, texto in etiquetas:
        etiqueta(dibujo, pivote, texto, fuente, escala, ocupadas, tamano)


def dibujar_ruta_anterior(dibujo, proyectar, ruta, *, z=.072, escala=1.0):
    """Proyecta en gris discontinuo los segmentos de una ruta registrada."""
    if ruta is None or len(ruta) < 2:
        return
    xyz = np.asarray(ruta, dtype=float)
    if xyz.shape[1] == 2:
        xyz = np.column_stack((xyz, np.full(len(xyz), z)))
    grosor = max(1, round(2 * escala))
    for par in zip(xyz[:-1], xyz[1:]):
        tramo = segmento_visible(proyectar, np.asarray(par), dibujo.im.size)
        if tramo is None:
            continue
        a, b = tramo
        delta = b - a
        largo = np.linalg.norm(delta)
        if largo < 2. * escala:
            continue
        unidad = delta / largo
        for inicio in np.arange(0., largo, 13. * escala):
            extremo = min(inicio + 8. * escala, largo)
            puntos = [tuple(a + inicio * unidad), tuple(a + extremo * unidad)]
            dibujo.line(puntos, fill=CONTORNO, width=grosor + max(2, round(2 * escala)))
            dibujo.line(puntos, fill=RUTA_ANTERIOR_COLOR, width=grosor)


def cajas_en_base(cajas, pose):
    """Transforma los ocho vértices sin sustituir el cuboide por otra AABB."""
    if not cajas:
        return []
    x, y, z, roll, pitch, rumbo = pose
    sx, sy, sz = np.sin([roll, pitch, rumbo])
    cx, cy, cz = np.cos([roll, pitch, rumbo])
    rx = np.array([[1., 0., 0.], [0., cx, -sx], [0., sx, cx]])
    ry = np.array([[cy, 0., sy], [0., 1., 0.], [-sy, 0., cy]])
    rz = np.array([[cz, -sz, 0.], [sz, cz, 0.], [0., 0., 1.]])
    giro = rz @ ry @ rx
    return [{**caja, "vertices_m": (vertices_caja(caja) - (x, y, z)) @ giro} for caja in cajas]
