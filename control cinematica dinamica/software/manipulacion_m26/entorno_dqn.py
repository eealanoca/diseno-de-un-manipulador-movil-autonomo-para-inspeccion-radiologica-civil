"""Banco cartesiano reducido de recogida, traslado y depósito de una pieza pasiva."""

import numpy as np

from politica_dqn import ACCIONES, DIRECCIONES, FASES, PASO_M, TOLERANCIA_M, codificar, proponer


LIMITE_PASOS = 120
PISO_M = np.array((-.27, -.26, -.17))
TECHO_M = np.array((.27, .25, .28))
ELEVACION_M = .130
SEPARACION_M = .018


class BancoCartesiano:
    """Tarea jerárquica con seis hitos y una compuerta geométrica por incremento."""

    def __init__(self, semilla, dominio):
        rng = np.random.default_rng(semilla)
        amplitud = .050 if dominio == "contraste" else .030
        dispersion = np.array((amplitud, amplitud, .024))
        origen = np.array((.079, .050, -.083)) + rng.uniform(-dispersion, dispersion)
        destino = np.array((-.105, -.101, -.074)) + rng.uniform(-dispersion, dispersion)
        arriba = np.array((0., 0., ELEVACION_M))
        self.metas = np.array((origen + .6 * arriba, origen, origen + arriba,
                               destino + arriba, destino, destino + .6 * arriba))
        self.posicion = np.array((-.058, .003, .071)) + rng.uniform(-dispersion, dispersion)
        self.caja = None
        if rng.uniform() < .50:
            proporcion = rng.uniform(.32, .68)
            centro = (1. - proporcion) * self.metas[2] + proporcion * self.metas[3]
            centro += rng.uniform(-.017, .017, 3)
            semiejes = rng.uniform((.012, .012, .010), (.035, .031, .024)) + SEPARACION_M
            self.caja = centro - semiejes, centro + semiejes
        self.fase = self.pasos = self.vetos = self.vetos_en_ruta = 0
        self.marcha_m = self.retorno = 0.
        self.finalizado = False

    @property
    def error(self):
        return self.metas[min(self.fase, len(FASES) - 1)] - self.posicion

    def incrementos(self):
        proyecciones = DIRECCIONES @ self.error
        longitudes = np.where(proyecciones > TOLERANCIA_M, np.minimum(PASO_M, proyecciones), PASO_M)
        return DIRECCIONES * longitudes[:, None]

    def compuerta(self):
        incrementos = self.incrementos()
        propuesta = self.posicion + incrementos
        permitido = ((propuesta >= PISO_M) & (propuesta <= TECHO_M)).all(axis=1)
        progreso = DIRECCIONES @ self.error > TOLERANCIA_M
        if self.fase != 3 or self.caja is None:
            return permitido & progreso, 0, 0
        inferior, superior = self.caja
        extremo_inf = np.minimum(self.posicion, propuesta)
        extremo_sup = np.maximum(self.posicion, propuesta)
        bloqueado = ((extremo_inf <= superior) & (extremo_sup >= inferior)).all(axis=1)
        total = int(bloqueado.sum())
        vetos_directos = int((bloqueado & progreso).sum())
        return permitido & ~bloqueado, total, vetos_directos

    def observar(self):
        if self.finalizado:
            mascara = np.zeros(len(ACCIONES), dtype=bool)
        else:
            mascara, _, _ = self.compuerta()
        return codificar(self.error, min(self.fase, len(FASES) - 1), mascara), mascara

    def paso(self, accion):
        mascara, vetos, en_ruta = self.compuerta()
        if self.finalizado or not mascara[accion]:
            raise ValueError("Movimiento fuera de las opciones habilitadas en el banco cartesiano.")
        error_anterior = np.abs(self.error).sum()
        desplazamiento = proponer(self.error, accion)
        self.posicion += desplazamiento
        self.marcha_m += float(np.abs(desplazamiento).sum())
        self.pasos += 1
        self.vetos += vetos
        self.vetos_en_ruta += en_ruta
        recompensa = -.16 + .60 * (error_anterior - np.abs(self.error).sum()) / PASO_M
        if np.max(np.abs(self.error)) <= TOLERANCIA_M:
            self.fase += 1
            recompensa += 2.
        self.finalizado = self.fase == len(FASES) or self.pasos == LIMITE_PASOS
        if self.finalizado:
            recompensa += 8. if self.fase == len(FASES) else -4.
        self.retorno += recompensa
        return recompensa
