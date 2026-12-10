"""Selección local del regreso a partir de la consigna del seguidor de hitos."""

from math import sqrt

import numpy as np

from control_movil import TEMPERATURA


HORIZONTE_RETORNO_S = .8
INSTANTES = np.linspace(0., HORIZONTE_RETORNO_S, 17)
LIMITE_GIRO_RAD_S = .63
MARGEN_CAJA_M = .015


def mandos(reference):
    """Mantiene la velocidad límite de seguimiento y el signo de la marcha."""
    v, w = reference
    velocidades = np.asarray([v, .76 * v, .50 * v, 0.])
    giros = np.clip(w + np.array([0., -.12, .12, -.24, .24]),
                    -LIMITE_GIRO_RAD_S, LIMITE_GIRO_RAD_S)
    pares = [(a, b) for a in velocidades for b in giros]
    pares.append((0., 0.))
    return np.asarray(list(dict.fromkeys(pares)))


class SelectorRetorno:
    def __init__(self, mapa, radio_base, ancho_base, limites_x):
        self.mapa = mapa
        self.radio_base = radio_base
        self.semi_ancho = ancho_base / 2.
        self.semi_largo = sqrt(radio_base ** 2 - self.semi_ancho ** 2)
        self.limites_x = limites_x

    def separacion_caja(self, curvas, rumbos, centros, semiejes):
        """Cota firmada de separación por los ejes de la huella y de la caja."""
        ejes = np.stack((np.cos(rumbos), np.sin(rumbos)), axis=-1)
        normal = np.stack((-ejes[..., 1], ejes[..., 0]), axis=-1)
        delta = centros - curvas
        caja = semiejes + .01 * INSTANTES[:, None]
        alcance = self.semi_largo * np.abs(ejes) + self.semi_ancho * np.abs(normal)
        separacion_xy = (np.abs(delta) - alcance - caja).max(axis=-1)
        longitudinal = (np.abs(np.sum(delta * ejes, axis=-1)) - self.semi_largo
                        - np.sum(caja * np.abs(ejes), axis=-1))
        transversal = (np.abs(np.sum(delta * normal, axis=-1)) - self.semi_ancho
                       - np.sum(caja * np.abs(normal), axis=-1))
        return np.maximum(separacion_xy, np.maximum(longitudinal, transversal))

    def evaluar(self, pose, referencia, caja, frente, acople):
        pares = mandos(referencia)
        v, w = pares.T
        giro = .5 * w[:, None] * INSTANTES
        avance = v[:, None] * INSTANTES * np.sinc(giro / np.pi)
        curvas = np.asarray(pose[:2]) + avance[..., None] * np.stack(
            (np.cos(pose[3] + giro), np.sin(pose[3] + giro)), axis=-1)
        distancias = self.mapa.claro(curvas.reshape(-1, 2)).reshape(curvas.shape[:2])
        minimo = np.min(distancias, axis=1)
        # Desde la franja de inflación se admite recuperar margen sin invadir la huella física.
        inicial = distancias[:, 0]
        umbral = np.maximum(self.radio_base, np.minimum(self.mapa.radio, inicial))
        admisibles = minimo >= umbral - 1.e-8
        admisibles &= (v <= 0.) | (frente > .43)
        claro = minimo - self.radio_base

        if caja is not None:
            centro = np.asarray(caja["centro_m"])
            medio = (np.asarray(caja["max_m"][:2]) - caja["min_m"][:2]) / 2.
            centros = centro + INSTANTES[:, None] * caja["velocidad_m_s"]
            centros[:, 0] = np.clip(centros[:, 0], self.limites_x[0] + medio[0],
                                    self.limites_x[1] - medio[0])
            rumbos = pose[3] + w[:, None] * INSTANTES
            distancia_caja = self.separacion_caja(curvas, rumbos, centros, medio)
            claro_caja = np.min(distancia_caja, axis=1)
            umbral_caja = np.clip(distancia_caja[:, 0], 0., MARGEN_CAJA_M)
            admisibles &= claro_caja >= umbral_caja - 1.e-8
            claro = np.minimum(claro, claro_caja)

        escala_v = max(.018, .26 * abs(referencia[0]))
        desviacion = (pares - referencia) / (escala_v, .16)
        coste = np.sum(desviacion ** 2, axis=1) + .16 * np.exp(-np.maximum(claro, 0.) / .075)
        pesos = np.zeros(len(pares))
        if admisibles.any():
            costos_validos = coste[admisibles]
            pesos[admisibles] = np.exp(-(costos_validos - costos_validos.min()) / TEMPERATURA)
            pesos /= pesos.sum()
            elegida = int(np.argmax(pesos))
            orden = pares[elegida].tolist()
        else:
            elegida, orden = None, [0., 0.]

        if elegida is None or np.linalg.norm(orden) < 1.e-8:
            regimen = "espera"
        elif acople:
            regimen = "acople"
        elif abs(orden[0]) < 1.e-8:
            regimen = "orientacion"
        else:
            regimen = "seguimiento"
        candidatos = [
            dict(v_m_s=float(a), w_rad_s=float(b), coste=float(c), peso=float(p),
                 claro_m=float(d), admisible=bool(ok), seleccionada=j == elegida,
                 xy=curva[::2].tolist())
            for j, ((a, b), c, p, d, ok, curva) in enumerate(
                zip(pares, coste, pesos, claro, admisibles, curvas, strict=True))
        ]
        return orden, dict(
            candidatos=candidatos, seleccion=orden if elegida is not None else None,
            paro_contingencia=elegida is None, regimen_retorno=regimen,
            horizonte_retorno_s=HORIZONTE_RETORNO_S, referencia_retorno=list(referencia),
        )
