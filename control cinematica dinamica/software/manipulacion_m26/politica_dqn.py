"""Inferencia de la política de seis movimientos del brazo en coordenadas base."""

from pathlib import Path

import numpy as np


PASO_M = 0.020
TOLERANCIA_M = 0.004
AVANCE_MIN_M = 0.002
ESCALA_M = 0.24
FASES = ("aproximar", "bajar_agarre", "levantar", "trasladar", "bajar_deposito", "retirar")
ACCIONES = ("+X", "-X", "+Y", "-Y", "+Z", "-Z")
DIRECCIONES = np.array(((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)))
N_ENTRADAS = 3 + len(FASES) + len(ACCIONES)
PARAMETROS = ("w1", "b1", "w2", "b2", "w3", "b3")


def proponer(error_m, accion):
    """Propone un incremento de 20 mm, recortado al alcanzar el hito."""
    error = np.asarray(error_m, dtype=float)
    direccion = DIRECCIONES[accion]
    proyeccion = error @ direccion
    avance = min(PASO_M, proyeccion) if proyeccion > TOLERANCIA_M else PASO_M
    return avance * direccion


def codificar(error_m, fase, mascara):
    error = np.asarray(error_m, dtype=float)
    admisibles = np.asarray(mascara, dtype=bool)
    if error.shape != (3,) or not np.isfinite(error).all() or not 0 <= fase < len(FASES):
        raise ValueError("La política requiere un error cartesiano finito y una fase válida.")
    if admisibles.shape != (len(ACCIONES),):
        raise ValueError("La máscara debe contener un permiso por movimiento cartesiano.")
    fase_activa = np.zeros(len(FASES), dtype=np.float32)
    fase_activa[fase] = 1.
    return np.r_[np.clip(error / ESCALA_M, -1.5, 1.5), fase_activa, admisibles].astype(np.float32)


def propagar(observaciones, parametros):
    w1, b1, w2, b2, w3, b3 = parametros
    h1 = np.maximum(observaciones @ w1 + b1, 0.)
    h2 = np.maximum(h1 @ w2 + b2, 0.)
    return h1, h2, h2 @ w3 + b3


class PoliticaDQN:
    """Evalúa los retornos Q y selecciona entre las acciones admitidas."""

    def __init__(self, ruta_npz):
        with np.load(Path(ruta_npz), allow_pickle=False) as red:
            self.parametros = tuple(red[nombre] for nombre in PARAMETROS)
        w1, b1, w2, b2, w3, b3 = self.parametros
        modelos_validos = (
            w1.ndim == w2.ndim == w3.ndim == 2 and w1.shape[0] == N_ENTRADAS
            and w2.shape[0] == w1.shape[1] == b1.size and w3.shape[0] == w2.shape[1] == b2.size
            and w3.shape[1] == b3.size == len(ACCIONES)
        )
        if not modelos_validos or not all(np.isfinite(p).all() for p in self.parametros):
            raise ValueError("El archivo de pesos es incompatible con la política cartesiana.")

    def elegir(self, error_m, fase, admisibles=None):
        if admisibles is None:
            admisibles = DIRECCIONES @ np.asarray(error_m, dtype=float) > TOLERANCIA_M
        admisibles = np.asarray(admisibles, dtype=bool)
        estado = codificar(error_m, fase, admisibles)
        if not admisibles.any():
            raise ValueError("No hay acciones admisibles para la política cartesiana.")
        valores = propagar(estado, self.parametros)[-1]
        return int(np.argmax(np.where(admisibles, valores, -np.inf))), valores
