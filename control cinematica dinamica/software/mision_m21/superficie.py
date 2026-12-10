"""Superficie LiDAR en perspectiva elevada para la vista de conducción."""

import numpy as np
from PIL import Image, ImageDraw

from cajas_render import dibujar_cajas, dibujar_ruta_anterior
from nube import LIMITE_SALTO_M, LIMITE_SALTO_REL, RANGO_M, color_rango


FONDO = "#101a28"
REJILLA = "#2b3c4f"
RUTA = "#ff974f"


def unitario(v):
    return v / np.linalg.norm(v)


class SuperficieLidar:
    def __init__(self, config, ancho, alto):
        self.ancho, self.alto = ancho, alto
        self.montaje = np.asarray(config["extrinseca_xyz_rpy"], dtype=float)
        r, p, y = self.montaje[3:]
        cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
        self.giro_sensor = np.array([
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ])
        self.ojo = np.array([-2.18, -1.27, 2.30])
        eje = unitario(np.array([1.88, 0.10, .34]) - self.ojo)
        derecha = unitario(np.cross(eje, [0., 0., 1.]))
        self.rotacion = np.stack((derecha, -np.cross(derecha, eje), eje), axis=1)
        self.centro = np.array([ancho * .44, alto * .55])
        self.focal = alto * .97

        celdas = np.arange(config["haz_horizontal"] * config["haz_vertical"])
        celdas = celdas.reshape(config["haz_vertical"], config["haz_horizontal"])
        a, b, c, d = [ind.ravel() for ind in
                      (celdas[:-1, :-1], celdas[:-1, 1:], celdas[1:, :-1], celdas[1:, 1:])]
        self.triangulos = np.concatenate([np.stack([a, b, c], axis=1),
                                         np.stack([b, d, c], axis=1)])
        self.base = Image.new("RGB", (ancho, alto), FONDO)
        rejilla = ImageDraw.Draw(self.base)
        for x in np.arange(-1., 8.):
            self.linea(rejilla, [[x, -3.2, 0.], [x, 3.2, 0.]], REJILLA)
        for y in np.arange(-3., 4.):
            self.linea(rejilla, [[-1.2, y, 0.], [7.7, y, 0.]], REJILLA)

    def proy(self, xyz):
        puntos = (np.asarray(xyz) - self.ojo) @ self.rotacion
        prof = puntos[..., 2]
        uv = self.centro + self.focal * puntos[..., :2] / np.maximum(prof[..., None], .1)
        return uv, prof

    def linea(self, dibujo, xyz, color, anchura=1):
        lista, prof = self.proy(xyz)
        if np.all(prof > .1):
            dibujo.line([tuple(p) for p in lista], fill=color, width=anchura, joint="curve")

    def render(self, xyz, ruta_local=None, radio=.296, *, cajas=(), ruta_anterior=None, fuente=None):
        plano = xyz.reshape(-1, 3)
        rango = np.linalg.norm(plano, axis=1)
        finitos = np.isfinite(rango) & (rango >= RANGO_M[0] - 1.e-4) & (rango <= RANGO_M[1] + 1.e-4)
        indices = self.triangulos[finitos[self.triangulos].all(axis=1)]
        valores = rango[indices]
        umbral = np.maximum(LIMITE_SALTO_M, LIMITE_SALTO_REL * valores.min(axis=1))
        continuos = np.ptp(valores, axis=1) <= umbral
        indices, valores = indices[continuos], valores[continuos]
        caras = plano[indices] @ self.giro_sensor.T + self.montaje[:3]
        pos, prof = self.proy(caras)
        visibles = ((prof > .1).all(axis=1)
                    & (pos.min(axis=1) < (self.ancho, self.alto)).all(axis=1)
                    & (pos.max(axis=1) >= 0).all(axis=1))
        pos, caras = pos[visibles], caras[visibles]
        orden = np.argsort(-prof[visibles].mean(axis=1))
        rgb = color_rango(valores[visibles].mean(axis=1)).astype("float32")
        norm = np.cross(caras[:, 1] - caras[:, 0], caras[:, 2] - caras[:, 0])
        luz = abs(norm @ np.array([-.37, -.44, .816])) / np.maximum(np.linalg.norm(norm, axis=1), 1.e-9)
        rgb = (rgb * (.78 + .22 * luz[:, None])).astype("uint8")

        salida = self.base.copy()
        dibujo = ImageDraw.Draw(salida)
        for i in orden:
            dibujo.polygon([tuple(p) for p in pos[i]], fill=tuple(rgb[i]))

        if ruta_anterior is not None:
            dibujar_ruta_anterior(dibujo, self.proy, ruta_anterior)
        if ruta_local is not None:
            xy = np.asarray(ruta_local)
            if len(xy) >= 2:
                en_escena = (xy[:, 0] > -1.1) & (xy[:, 0] < 7.7) & (abs(xy[:, 1]) < 3.1)
                for i in np.flatnonzero(en_escena[:-1] & en_escena[1:]):
                    tramo = np.column_stack((xy[i:i + 2], [.06, .06]))
                    self.linea(dibujo, tramo, "#221720", 6)
                    self.linea(dibujo, tramo, RUTA, 3)
        angulo = np.linspace(0, 2 * np.pi, 32)
        marca = np.column_stack((radio * np.cos(angulo), radio * np.sin(angulo), .065 * np.ones(len(angulo))))
        uv, _ = self.proy(marca)
        dibujo.polygon([tuple(p) for p in uv], fill=FONDO, outline="#e5eff5", width=2)
        uv, _ = self.proy([[.34, 0., .10], [-.15, .16, .10], [-.08, 0., .10], [-.15, -.16, .10]])
        dibujo.polygon([tuple(p) for p in uv], fill="#f4faff")
        if cajas:
            dibujar_cajas(dibujo, self.proy, cajas, fuente, reservas=((389, 5, 556, 118), (7, 8, 195, 40)))
        return salida, len(orden)
