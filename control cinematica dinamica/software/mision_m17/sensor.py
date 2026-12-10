"""Modelo temporal del monitor gamma comercial en la simulación M17."""

from dataclasses import dataclass
from math import exp, isfinite, log

import numpy as np


@dataclass(frozen=True)
class LecturaGamma:
    t_s: float
    indicador: float | None
    estado: str
    entrada: float


class RespuestaGamma:
    """Filtro de primer orden con T90 de ficha y telemetría muestreada.

    El factor de transferencia expresa la hipótesis entre el tally M12
    en silicio y la magnitud que indica el instrumento. El rango se
    aplica a la indicación filtrada. Una saturación es un fallo y una
    indicación inferior al rango solo proporciona una cota superior.
    """

    def __init__(self, instrumentacion):
        self.minimo = float(instrumentacion["minimo"])
        self.maximo = float(instrumentacion["maximo"])
        self.t90_s = float(instrumentacion["t90_s"])
        self.factor = float(instrumentacion["factor_GySi_a_indicacion"])
        self.periodo_s = float(instrumentacion["periodo_s"])
        self.caducidad_s = float(instrumentacion["caducidad_s"])
        if not (0 <= self.minimo < self.maximo
                and self.t90_s > 0 and self.factor > 0
                and 0 < self.periodo_s < self.caducidad_s):
            raise ValueError("Rango, respuesta, conversión o tiempos de instrumento inválidos")
        self.ultimo_t_s = self.proximo_t_s = None
        self.valor = self.entrada = float("nan")

    def actualizar(self, t_s, tasa_GySi_s):
        if self.ultimo_t_s is not None and t_s <= self.ultimo_t_s:
            raise ValueError("El reloj de instrumento debe ser creciente")
        entrada = tasa_GySi_s * self.factor
        if self.ultimo_t_s is None:
            self.valor, self.proximo_t_s = entrada, t_s
        elif isfinite(self.entrada) and isfinite(self.valor):
            memoria = exp(-log(10.) * (t_s-self.ultimo_t_s) / self.t90_s)
            self.valor = memoria*self.valor + (1-memoria)*self.entrada
        else:
            self.valor = entrada
        self.ultimo_t_s, self.entrada = t_s, entrada
        if t_s + 1e-9 < self.proximo_t_s:
            return None
        while self.proximo_t_s <= t_s + 1e-9:
            self.proximo_t_s += self.periodo_s
        if not isfinite(entrada) or not isfinite(self.valor):
            return LecturaGamma(t_s, None, "sin_cobertura", entrada)
        if self.valor > self.maximo:
            return LecturaGamma(t_s, self.maximo, "saturado", entrada)
        if self.valor < self.minimo:
            return LecturaGamma(t_s, self.minimo, "bajo_rango", entrada)
        return LecturaGamma(t_s, self.valor, "operativo", entrada)


def tasa_sonda_mapa(modelo, pose):
    """Muestrea rate del escenario; en zonas sin media usa respaldo M12."""
    m = modelo.medir(pose)
    return float(m.media_Gy_s[0] if np.isfinite(m.media_Gy_s[0]) else m.cota_Gy_s[0])
