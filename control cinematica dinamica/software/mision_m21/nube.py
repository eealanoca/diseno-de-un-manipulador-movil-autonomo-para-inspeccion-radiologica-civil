"""Imagen de rango en perspectiva a partir de XYZ del PointCloud2 organizado."""

import numpy as np

from nube_bin import leer_paquetes


RANGO_M = (0.07, 8.)
CAMPO_HORIZONTAL_DEG = 106.
SIN_RETORNO = (213, 223, 232)
LIMITE_SALTO_M = .16
LIMITE_SALTO_REL = .14
PALETA = np.array([[68, 1, 84], [71, 44, 123], [58, 82, 139],
                   [44, 114, 142], [32, 144, 140], [40, 174, 127],
                   [94, 201, 97], [173, 220, 48], [253, 231, 36]])


def cargar(archivo, columnas, capas):
    nubes = list(leer_paquetes(archivo, columnas, capas))
    if not nubes:
        raise ValueError(f"No se encontraron mensajes en {archivo}")
    sellos = np.array([sello for sello, _ in nubes], dtype=np.int64)
    if np.any(np.diff(sellos) <= 0):
        raise ValueError(f"Sellos ROS 2 desordenados o duplicados en {archivo}")
    xyz = np.stack([np.frombuffer(d, dtype="<f4").reshape(capas, columnas, 3) for _, d in nubes])
    return sellos, xyz


def color_rango(rango):
    escala = np.linspace(0., RANGO_M[1], len(PALETA))
    seguro = np.nan_to_num(rango)
    rgb = np.stack([np.interp(seguro, escala, canal) for canal in PALETA.T], axis=-1).astype("uint8")
    rgb[~np.isfinite(rango)] = SIN_RETORNO
    return rgb


class ImagenRango:
    """Muestrea rayos de cámara sobre la malla angular de la nube, respetando los saltos."""

    def __init__(self, config, ancho, alto):
        self.ancho, self.alto = ancho, alto
        self.focal = ancho / (2 * np.tan(np.deg2rad(CAMPO_HORIZONTAL_DEG / 2)))
        self.cx, self.cy = (ancho - 1) / 2, (alto - 1) / 2
        self.columnas, self.capas = config["haz_horizontal"], config["haz_vertical"]
        y = (self.cx - np.arange(ancho)) / self.focal
        z = (self.cy - np.arange(alto)) / self.focal
        azimut = np.rad2deg(np.arctan(y))
        elevacion = np.rad2deg(np.arctan2(z[:, None], np.sqrt(1 + y ** 2)))
        self.ix = self.indice_angular(azimut, config["azimut_deg"], self.columnas)
        self.iy = self.indice_angular(elevacion, config["elevacion_deg"], self.capas)
        self.valido = ((self.ix >= 0) & (self.ix <= self.columnas - 1)
                       & (self.iy >= 0) & (self.iy <= self.capas - 1))
        x0 = np.clip(np.floor(self.ix).astype(int), 0, self.columnas - 2)
        y0 = np.clip(np.floor(self.iy).astype(int), 0, self.capas - 2)
        dx, dy = np.clip(self.ix - x0, 0, 1), np.clip(self.iy - y0, 0, 1)
        self.vecinos = ((y0, x0, (1 - dx) * (1 - dy)), (y0, x0 + 1, dx * (1 - dy)),
                        (y0 + 1, x0, (1 - dx) * dy), (y0 + 1, x0 + 1, dx * dy))
        self.cercano = (np.clip(np.rint(self.iy).astype(int), 0, self.capas - 1),
                        np.clip(np.rint(self.ix).astype(int), 0, self.columnas - 1))

    @staticmethod
    def indice_angular(angulo, limites, n):
        minimo, maximo = limites
        return (angulo - minimo) * (n - 1) / (maximo - minimo)

    def proyectar(self, xyz):
        rango = np.linalg.norm(xyz, axis=2)
        medido = (np.isfinite(rango) & (rango >= RANGO_M[0] - .0001)
                  & (rango <= RANGO_M[1] + .0001))
        cercano = rango[self.cercano]
        visible = self.valido & medido[self.cercano]
        umbral = np.maximum(LIMITE_SALTO_M, LIMITE_SALTO_REL * np.where(visible, cercano, 0))
        suma = np.zeros(visible.shape)
        pesos = np.zeros(visible.shape)
        for j, i, peso in self.vecinos:
            vecino = rango[j, i]
            validos = visible & medido[j, i]
            salto = abs(np.where(validos, vecino, 0) - np.where(validos, cercano, 0))
            continuos = validos & (salto <= umbral)
            suma += np.where(continuos, vecino, 0) * peso
            pesos += continuos * peso
        resultado = np.divide(suma, pesos, out=cercano.astype("float64"), where=pesos > 0)
        resultado[~visible] = np.nan
        return resultado.astype("<f4"), int(medido.sum())
