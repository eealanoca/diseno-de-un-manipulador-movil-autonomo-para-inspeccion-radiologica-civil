"""Proyecta la preferencia de las maniobras viables sobre el piso."""

import math

from matplotlib import colormaps
import numpy as np


PASO_M = .045
SIGMA_M = .065
UMBRAL_VISUAL = .02
PALETA = colormaps["viridis"]


def color_paso(peso):
    return np.asarray(PALETA(np.sqrt(np.clip(peso, 0., 1.)), bytes=True))[..., :3]


def distancias_minimas_cuadradas(celdas, linea):
    diferencia = celdas[:, None, :] - linea[:-1]
    segmentos = np.diff(linea, axis=0)
    norma = np.maximum(np.einsum("ij,ij->i", segmentos, segmentos), 1.e-12)
    u = np.clip(np.einsum("ijk,jk->ij", diferencia, segmentos) / norma, 0., 1.)
    resto = diferencia - u[:, :, None] * segmentos
    return np.min(np.einsum("ijk,ijk->ij", resto, resto), axis=1)


def borde_movil(candidata, yaw, radio, horizonte):
    """Recorre el extremo de la huella en el sentido de la marcha."""
    xy = np.asarray(candidata['xy'], dtype=float)
    theta = yaw + candidata['w_rad_s'] * np.linspace(0., horizonte, len(xy))
    offset = np.copysign(radio, candidata['v_m_s'])
    return xy + offset * np.column_stack((np.cos(theta), np.sin(theta)))


def campo_paso(candidatas, x, y, yaw, limites_x, distancia_muro=None, *,
               sentido=1., radio=0., horizonte=0.):
    rutas = []
    for c in candidatas:
        if c['admisible'] and c['peso'] > 0. and sentido * c['v_m_s'] > 0.:
            curva = borde_movil(c, yaw, radio, horizonte) if radio else np.asarray(c['xy'], dtype=float)
            rutas.append((float(c['peso']), curva))
    if not rutas:
        return np.empty((0, 2)), np.empty(0), np.empty((0, 4, 2))
    origen = np.array([x, y])
    eje = sentido * np.array([np.cos(yaw), np.sin(yaw)])
    lateral = np.array([-eje[1], eje[0]])
    avance_max = max(np.max((curva - origen) @ eje) for _, curva in rutas) + .18
    if avance_max <= .10:
        return np.empty((0, 2)), np.empty(0), np.empty((0, 4, 2))
    paso = .023 if radio else PASO_M
    u, v = np.meshgrid(np.arange(max(.095, radio - .06), avance_max, paso), np.arange(-.90, .91, paso))
    centros = origen + u.ravel()[:, None] * eje + v.ravel()[:, None] * lateral
    dentro = ((centros[:, 0] > limites_x[0] + .035) & (centros[:, 0] < limites_x[1] - .035)
              if distancia_muro is None else distancia_muro(centros) >= .045)
    centros = centros[dentro]
    if not len(centros):
        return centros, np.empty(0), np.empty((0, 4, 2))
    pesos = np.zeros(len(centros))
    for peso, curva in rutas:
        dist = distancias_minimas_cuadradas(centros, curva)
        pesos += peso * np.exp(-dist / (2 * SIGMA_M ** 2))
    mascara = pesos >= (.008 if radio else UMBRAL_VISUAL)
    centros, pesos = centros[mascara], pesos[mascara]
    esquinas = (np.array([-1., 1., 1., -1.])[:, None] * eje
                + np.array([-1., -1., 1., 1.])[:, None] * lateral) * (paso / 2)
    return centros, pesos, centros[:, None, :] + esquinas


def dibujar_paso(dibujo, camara, candidatas, pose, yaw, limites_x, distancia_muro=None, **opciones):
    _, pesos, esquinas = campo_paso(candidatas, pose[0], pose[1], yaw, limites_x, distancia_muro, **opciones)
    capas = np.full((*esquinas.shape[:2], 1), .031)
    coords, profundidad = camara.proyectar(np.concatenate((esquinas, capas), axis=-1))
    validas = (
        (profundidad > .12).all(axis=1)
        & (coords.min(axis=1) <= camara.dimensiones).all(axis=1)
        & (coords.max(axis=1) >= 0.).all(axis=1)
    )
    colores = color_paso(pesos)
    for cara, rgb, peso in zip(coords[validas], colores[validas], pesos[validas]):
        if opciones.get('radio'):
            alpha = int(230 * math.sqrt(min(1., max(0., (peso - .008) / .072))))
        else:
            alpha = int(160 + 95 * np.sqrt(min(1., peso)))
        dibujo.polygon([tuple(p) for p in cara], fill=tuple(int(x) for x in rgb) + (alpha,))


def par(candidata):
    return float(candidata["v_m_s"]), float(candidata["w_rad_s"])


def validar_orden(decision):
    """Verifica que el peso visual y la maniobra solicitada procedan del registro."""
    candidatas = decision.get("candidatos", ())
    if not candidatas:
        return
    if len({par(c) for c in candidatas}) != len(candidatas):
        raise ValueError(f"Candidatas duplicadas en t={decision['t_s']}.")
    pesos = [float(c["peso"]) for c in candidatas]
    if not all(math.isfinite(p) and 0. <= p <= 1. for p in pesos):
        raise ValueError(f"Pesos inválidos en t={decision['t_s']}.")
    if any(p > 1.e-8 and not c["admisible"] for p, c in zip(pesos, candidatas)):
        raise ValueError(f"Peso positivo para una orden excluida en t={decision['t_s']}.")
    elegidas = [c for c in candidatas if c["seleccionada"]]
    if decision.get("paro_contingencia") and not elegidas:
        if any(pesos) or any(c["admisible"] for c in candidatas) or decision.get("seleccion") is not None:
            raise ValueError(f"Paro de contingencia incoherente en t={decision['t_s']}.")
        return
    if len(elegidas) != 1:
        raise ValueError(f"Selección ambigua en t={decision['t_s']}.")
    seleccion = decision["seleccion"]
    if (not seleccion or not np.allclose(par(elegidas[0]), seleccion, atol=1.e-6)
            or abs(sum(pesos) - 1.) > 1.e-4 or abs(float(elegidas[0]["peso"]) - max(pesos)) > 1.e-5):
        raise ValueError(f"La selección o su normalización no coincide en t={decision['t_s']}.")

