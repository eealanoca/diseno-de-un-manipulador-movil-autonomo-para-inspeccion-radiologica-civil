"""Seguimiento planar del cruce y selección reproducible de un mando (v, ω)."""

from collections import deque

import numpy as np


VELOCIDADES_M_S = np.array([0., .11, .22, .33, .44])
GIROS_RAD_S = np.linspace(-.60, .60, 7)
TEMPERATURA = .35
HORIZONTE_S = 2.4
INSTANTES = np.linspace(0., HORIZONTE_S, 25)
VIDA_TRAZA_S = .66


def giro(rad):
    return np.arctan2(np.sin(rad), np.cos(rad))


class Seguidor:
    """Asocia grupos de retornos que no pertenecen al mapa permanente."""

    def __init__(self, mapa, limites_x):
        self.mapa = mapa
        self.limites_x = limites_x
        self.historia = deque(maxlen=5)
        self.sello = -np.inf
        self.caja = None

    def observar(self, sello, pose, rangos):
        if sello <= self.sello + 1e-9:
            return
        self.sello = sello
        if self.historia and sello - self.historia[-1][0] > VIDA_TRAZA_S:
            self.historia.clear()
            self.caja = None

        rangos = np.asarray(rangos)
        origen = np.asarray(pose[:2])
        yaw = pose[3]
        sx, sy, _, _, _, rumbo = self.mapa.lidar
        origen = origen + np.array([sx*np.cos(yaw)-sy*np.sin(yaw),
                                    sx*np.sin(yaw)+sy*np.cos(yaw)])
        a = self.mapa.angulos + yaw + rumbo
        utiles = np.isfinite(rangos) & (rangos >= .085) & (rangos < 3.96)
        puntos = origen + np.column_stack((np.cos(a[utiles]), np.sin(a[utiles]))) * rangos[utiles, None]
        distancias = self.mapa.claro(puntos)
        indices = np.flatnonzero(utiles)
        corredor = (puntos[:, 0] > self.limites_x[0]) & (puntos[:, 0] < self.limites_x[1])
        candidatos = (distancias > .075) & corredor
        puntos, indices = puntos[candidatos], indices[candidatos]
        if len(puntos) < 4:
            return
        cortes = (np.diff(indices) > 2) | (np.linalg.norm(np.diff(puntos, axis=0), axis=1) > .18)
        grupos = np.split(puntos, np.flatnonzero(cortes) + 1)
        grupos = [g for g in grupos if len(g) >= 4 and .07 <= np.max(np.ptp(g, axis=0)) <= .85]
        if not grupos:
            return
        if self.caja is None:
            nube = min(grupos, key=lambda g: np.linalg.norm(np.mean(g, axis=0) - origen))
        else:
            prediccion = self.caja["centro_m"] + (sello-self.caja["sello_s"]) * self.caja["velocidad_m_s"]
            nube = min(grupos, key=lambda g: np.linalg.norm(np.mean(g, axis=0) - prediccion))
            if np.linalg.norm(np.mean(nube, axis=0) - prediccion) > .48:
                return
        inferior, superior = np.quantile(nube, (.05, .95), axis=0)
        centro = (superior + inferior) * .5
        extension = superior - inferior
        mitad = np.maximum(extension * .5 + .025, [.18, .19])
        # Si se ve principalmente una cara, sitúa el interior lejos del observador.
        # El extremo cercano conserva un margen de 40 mm sobre los retornos.
        for eje in (0, 1):
            distancia_cara = abs(centro[eje] - origen[eje])
            if (distancia_cara > .15 and extension[eje] < .75*extension[1-eje]
                    and extension[eje] < .16):
                centro[eje] += np.sign(centro[eje]-origen[eje]) * max(0., mitad[eje]-.04-extension[eje]/2)
        self.historia.append((sello, centro))
        historial = np.array([(t, *c) for t, c in self.historia])
        # Una regresión temporal reduce el salto de centro al cambiar la cara visible.
        tau = historial[:, 0] - historial[:, 0].mean()
        norma = float(tau @ tau)
        vx = float(tau @ historial[:, 1] / norma) if norma > .02 else 0.
        vel = np.array([np.clip(vx, -.75, .75), 0.])
        centro[1] = float(np.median(historial[:, 2]))
        self.caja = dict(centro_m=centro, velocidad_m_s=vel, mitad_m=mitad, sello_s=float(sello),
                         muestras=len(nube), observaciones=len(self.historia))

    def al_tiempo(self, t):
        if self.caja is None or not -1e-9 <= t-self.caja["sello_s"] <= VIDA_TRAZA_S:
            return None
        caja = self.caja
        centro = caja["centro_m"] + (t-caja["sello_s"]) * caja["velocidad_m_s"]
        a, b = centro-caja["mitad_m"], centro+caja["mitad_m"]
        return dict(id="M1", min_m=[*a, 0.], max_m=[*b, .60], centro_m=centro.tolist(),
                    velocidad_m_s=caja["velocidad_m_s"].tolist(), t_lidar_s=caja["sello_s"],
                    muestras=caja["muestras"], observaciones=caja["observaciones"])


class Selector:
    def __init__(self, mapa, periodo, limites_x):
        self.mapa = mapa
        self.periodo = periodo
        self.limites_x = limites_x
        v, w = np.meshgrid(VELOCIDADES_M_S, GIROS_RAD_S, indexing="ij")
        self.v, self.w = v.ravel(), w.ravel()
        self.paro = np.flatnonzero((self.v == 0.) & (self.w == 0.))[0]

    def meta_lateral(self, origen, destino, caja):
        """Con la caja casi inmóvil, orienta hacia el hueco más ancho que queda."""
        if caja is None or caja["observaciones"] < 3:
            return destino, False
        centro = caja["centro_m"]
        velocidad = caja["velocidad_m_s"][0]
        punto_medio = .5 * sum(self.limites_x)
        alejandose = abs(centro[0]-punto_medio) > .14 and (centro[0]-punto_medio)*velocidad > 0.
        if abs(velocidad) > .08 and not alejandose:
            return destino, False
        if not -.45 < centro[1] - origen[1] < 1.45:
            return destino, False
        radio = self.mapa.radio + .035
        oeste = (self.limites_x[0] + radio, caja["min_m"][0] - radio)
        este = (caja["max_m"][0] + radio, self.limites_x[1] - radio)
        paso = max((oeste, este), key=lambda lados: lados[1] - lados[0])
        if paso[1] - paso[0] < .04:
            return destino, False
        x = .5 * (paso[0] + paso[1])
        y = max(centro[1] + .55, origen[1] + .42)
        return np.array([x, y]), True

    def elegir(self, pose, meta, limite, v_previa, caja, frente):
        origen = np.asarray(pose[:2])
        yaw = pose[3]
        v, w = self.v[:, None], self.w[:, None]
        giro_medio = .5 * w * INSTANTES
        distancia = v * INSTANTES * np.sinc(giro_medio/np.pi)
        puntos = origen + distancia[..., None] * np.stack(
            (np.cos(yaw+giro_medio), np.sin(yaw+giro_medio)), axis=-1)
        destino, desvio_lateral = self.meta_lateral(origen, np.asarray(meta[:2]), caja)
        direccion = destino - origen
        d_meta = np.linalg.norm(direccion)
        unitario = direccion/max(.001, d_meta)
        siguiente = puntos[:, -1, :] - origen
        progreso = np.clip(siguiente @ unitario, -.4, d_meta)
        lateral = np.abs(siguiente[:, 0] * unitario[1] - siguiente[:, 1] * unitario[0])
        error_rumbo = abs(giro(yaw+self.w*HORIZONTE_S-np.arctan2(direccion[1], direccion[0])))
        margen_vel = min(limite, max(0., v_previa) + .55*self.periodo)
        admisible = ((self.v <= margen_vel + 1e-8)
                     & (self.mapa.claro(puntos.reshape(-1, 2)).reshape(len(self.v), -1).min(axis=1)
                        >= self.mapa.radio - 1e-8))
        claro = np.full(len(self.v), np.inf)
        riesgo = np.zeros(len(self.v))
        if caja is not None:
            centro = np.array(caja["centro_m"])
            velocidad = np.array(caja["velocidad_m_s"])
            mitad = (np.array(caja["max_m"][:2])-np.array(caja["min_m"][:2])) * .5
            previsto = centro + INSTANTES[:, None] * velocidad
            # Una caja dentro del pasillo no puede perpetuar una traslación que atraviese el muro.
            previsto[:, 0] = np.clip(previsto[:, 0], self.limites_x[0]+mitad[0], self.limites_x[1]-mitad[0])
            restante = np.maximum(0., np.abs(puntos-previsto)-mitad-.018*INSTANTES[None, :, None])
            claro = np.linalg.norm(restante, axis=-1).min(axis=1) - self.mapa.radio
            admisible &= claro >= .015
            riesgo = 2.8 * np.exp(-np.maximum(0., claro)/.14)

        # Conserva la protección frontal del lazo y habilita el paro si todas las salidas quedan bloqueadas.
        admisible &= (frente > .43) | (self.v == 0.)
        coste = 2.4 * (1.-progreso/max(.10, min(d_meta, max(.11, limite)*HORIZONTE_S)))
        coste += 2.4*lateral + .62*error_rumbo + .16*abs(self.w) + riesgo
        coste[(self.v == 0.) & (self.w != 0.)] += .33 + (1.0 if caja is not None else 0.)
        if caja is not None:
            # En espera se vuelve a medir antes de comprometer traslación, sin premiar giros inmóviles.
            if desvio_lateral:
                error_actual = abs(giro(yaw-np.arctan2(direccion[1], direccion[0])))
                mejora = (self.v > 0.) | (error_rumbo < error_actual - .03)
                if np.any(admisible & mejora):
                    coste[self.paro] = 8.
                    coste[(self.v == 0.) & ~mejora & (self.w != 0.)] += 3.
            else:
                coste[self.paro] = min(coste[self.paro], 2.10 + .27*riesgo[self.paro])
        pesos = np.zeros_like(coste)
        k = self.paro
        existe_admisible = bool(np.any(admisible))
        if existe_admisible:
            minimo = np.min(coste[admisible])
            pesos[admisible] = np.exp(-(coste[admisible]-minimo)/TEMPERATURA)
            pesos /= np.sum(pesos)
            k = int(np.argmax(pesos))
        modo = "avance"
        if caja is not None:
            if k == self.paro:
                modo = "espera"
            elif desvio_lateral or lateral[k] > .065 or abs(self.w[k]) >= .19:
                modo = "desvio"
        candidatos = [
            dict(v_m_s=float(a), w_rad_s=float(b), coste=float(c), peso=float(p),
                 claro_m=float(d) if np.isfinite(d) else None, admisible=bool(ok),
                 seleccionada=existe_admisible and j == k, xy=curva[::4].tolist())
            for j, (a, b, c, p, d, ok, curva) in enumerate(
                zip(self.v, self.w, coste, pesos, claro, admisible, puntos, strict=True))
        ]
        return [float(self.v[k]), float(self.w[k])], modo, candidatos
