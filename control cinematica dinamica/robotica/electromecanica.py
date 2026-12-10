"""Dinámica media de seis motores equivalentes y linealización de C0696."""

import numpy as np

from robotica.dinamica import aceleracion, pares_requeridos


def derivada_estado(estado, entradas, modelo, cargado=True):
    q, nu, corriente = estado[:7], estado[7:13], estado[13:]
    motor = modelo.motor
    N = motor["reduccion"]
    par = N*motor["k_t_Nm_A"]*corriente
    qd, nud = aceleracion(q, nu, par, modelo, cargado)
    idot = ((entradas - motor["resistencia_ohm"]*corriente - motor["k_e_V_s_rad"]*N*nu)
            / motor["inductancia_H"])
    return np.r_[qd, nud, idot]


def equilibrio(q, modelo, cargado=True):
    cero = np.zeros(6)
    motor = modelo.motor
    corriente = pares_requeridos(q, cero, cero, modelo, cargado) / (
        motor["reduccion"]*motor["k_t_Nm_A"])
    return np.r_[q, cero, corriente], motor["resistencia_ohm"]*corriente


def diferencias(funcion, estado, paso=1e-6):
    estado = np.asarray(estado, dtype=float)
    delta = paso*np.maximum(1., np.abs(estado))
    columnas = []
    for i, ancho in enumerate(delta):
        d = np.zeros_like(estado)
        d[i] = ancho
        columnas.append((funcion(estado + d) - funcion(estado - d)) / (2*ancho))
    return np.column_stack(columnas)


def linealizar(x, u, modelo, cargado=True):
    A = diferencias(lambda estado: derivada_estado(estado, u, modelo, cargado), x)
    motor = modelo.motor
    B = np.vstack((np.zeros((13, 6)), np.diag(1 / motor["inductancia_H"])))
    return A, B


def rango_alcanzable(A, B, tolerancia=1e-10):
    """Base ortonormal del espacio de Krylov evitando potencias mal escaladas."""
    escala = max(np.linalg.norm(A, ord=2), 1.)
    candidatos = B / max(np.linalg.norm(B, ord=2), 1.)
    anterior = 0
    for _ in range(A.shape[0] + 1):
        U, s, _ = np.linalg.svd(candidatos, full_matrices=False)
        rango = int(np.sum(s > tolerancia))
        if rango == anterior or rango == A.shape[0]:
            return rango
        base = U[:, :rango]
        candidatos = np.column_stack((base, A @ base / escala))
        anterior = rango
    return anterior
