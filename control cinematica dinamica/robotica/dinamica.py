"""Dinámica rígida, proyección diferencial y contacto viscoelástico reducido."""

import numpy as np

from robotica.cinematica import (
    cadena, deriva_proyeccion, jacobiano, jacobiano_punto, proyeccion,
)


def piezas(modelo, cargado):
    return (*modelo.cuerpos[:-1], modelo.carga) if cargado else modelo.cuerpos


def masa_gravedad(q, modelo, cargado=True):
    p, R, ejes = cadena(q, modelo.geo)
    M = np.zeros((7, 7), dtype=p.dtype)
    G = np.zeros(7, dtype=p.dtype)
    U = 0.
    g = modelo.geo.g
    for i, cuerpo in enumerate(piezas(modelo, cargado)):
        centro = p[i] + R[i] @ cuerpo.com
        J = jacobiano_punto(centro, p, ejes, i)
        Jv, Jw = J[:3], J[3:]
        I = R[i] @ cuerpo.inercia @ R[i].T
        M += cuerpo.masa * (Jv.T @ Jv) + Jw.T @ I @ Jw
        G += cuerpo.masa * g * Jv[2]
        U += cuerpo.masa * g * centro[2]
    return M, G, U


def coriolis(q, qd, modelo, cargado=True):
    """Christoffel de primera especie usando derivación por paso complejo."""
    derivadas = np.zeros((7, 7, 7))
    for k in range(2, 7):
        desplazada = np.asarray(q, dtype=complex).copy()
        desplazada[k] += 1e-25j
        derivadas[:, :, k] = masa_gravedad(desplazada, modelo, cargado)[0].imag / 1e-25
    coef = (derivadas + derivadas.transpose(0, 2, 1)
            - derivadas.transpose(2, 0, 1))/2
    return coef @ qd


def euler_lagrange(q, qd, qdd, modelo, cargado=True):
    M, G, _ = masa_gravedad(q, modelo, cargado)
    return M @ qdd + coriolis(q, qd, modelo, cargado) @ qd + G


def newton_euler(q, qd, qdd, modelo, cargado=True):
    """Recursión hacia delante de aceleraciones y hacia atrás de fuerzas/momentos."""
    p, R, ejes = cadena(q, modelo.geo)
    giros, alfa, aceleracion = np.zeros((3, 5, 3), dtype=p.dtype)
    giros[0], alfa[0] = ejes[0]*qd[2], ejes[0]*qdd[2]
    aceleracion[0] = [qdd[0], qdd[1], 0]
    fuerzas, momentos = np.zeros((2, 5, 3), dtype=p.dtype)
    for i, cuerpo in enumerate(piezas(modelo, cargado)):
        if i:
            r = p[i] - p[i-1]
            giros[i] = giros[i-1] + ejes[i]*qd[i+2]
            alfa[i] = (alfa[i-1] + ejes[i]*qdd[i+2]
                       + np.cross(giros[i-1], ejes[i]*qd[i+2]))
            aceleracion[i] = (aceleracion[i-1] + np.cross(alfa[i-1], r)
                              + np.cross(giros[i-1], np.cross(giros[i-1], r)))
        rc = R[i] @ cuerpo.com
        ac = aceleracion[i] + np.cross(alfa[i], rc) + np.cross(giros[i], np.cross(giros[i], rc))
        I = R[i] @ cuerpo.inercia @ R[i].T
        fuerzas[i] = cuerpo.masa * (ac + np.array([0, 0, modelo.geo.g]))
        momentos[i] = I @ alfa[i] + np.cross(giros[i], I @ giros[i]) + np.cross(rc, fuerzas[i])
    generalizadas = np.empty(7, dtype=p.dtype)
    for i in range(4, 0, -1):
        generalizadas[i+2] = ejes[i] @ momentos[i]
        momentos[i-1] += momentos[i] + np.cross(p[i] - p[i-1], fuerzas[i])
        fuerzas[i-1] += fuerzas[i]
    generalizadas[:2] = fuerzas[0, :2]
    generalizadas[2] = momentos[0, 2]
    return generalizadas


def inercias_giro(modelo):
    motor = modelo.motor
    return motor["inercia_rotor_kg_m2"]*motor["reduccion"]**2 + np.r_[
        np.repeat(modelo.inercia_rueda, 2), np.zeros(4)]


def friccion(nu, modelo):
    m = modelo.motor
    return (m["friccion_viscosa_Nm_s_rad"]*nu
            + m["friccion_coulomb_Nm"]*np.tanh(nu/m["suavizado_friccion_rad_s"]))


def terminos_reducidos(q, nu, modelo, cargado=True):
    S = proyeccion(q, modelo.geo)
    M, _, U = masa_gravedad(q, modelo, cargado)
    H = S.T @ M @ S + np.diag(inercias_giro(modelo))
    b = S.T @ newton_euler(q, S @ nu, deriva_proyeccion(q, nu, modelo.geo), modelo, cargado)
    return S, H, b, U


def pares_requeridos(q, nu, nud, modelo, cargado=True, wrench=None, disipar=True):
    S, H, b, _ = terminos_reducidos(q, nu, modelo, cargado)
    externo = 0 if wrench is None else (jacobiano(q, modelo.geo) @ S).T @ wrench
    return H @ nud + b + (friccion(nu, modelo) if disipar else 0) - externo


def aceleracion(q, nu, par, modelo, cargado=True, wrench=None, disipar=True):
    S, H, b, _ = terminos_reducidos(q, nu, modelo, cargado)
    externo = 0 if wrench is None else (jacobiano(q, modelo.geo) @ S).T @ wrench
    nud = np.linalg.solve(H, par - b - (friccion(nu, modelo) if disipar else 0) + externo)
    return S @ nu, nud


def energia(q, nu, modelo, cargado=True):
    S = proyeccion(q, modelo.geo)
    M, _, U = masa_gravedad(q, modelo, cargado)
    qd = S @ nu
    return (qd @ M @ qd + (nu**2) @ inercias_giro(modelo))/2 + U


def reaccion_lateral(q, nu, nud, modelo, cargado=True, wrench=None):
    """Fuerza resultante del vínculo ideal, positiva a la izquierda de la base."""
    geo = modelo.geo
    S = proyeccion(q, geo)
    qdd = S @ nud + deriva_proyeccion(q, nu, geo)
    esfuerzo = newton_euler(q, S @ nu, qdd, modelo, cargado)
    if wrench is not None:
        esfuerzo -= jacobiano(q, geo).T @ wrench
    return np.array([-np.sin(q[2]), np.cos(q[2])]) @ esfuerzo[:2]


def contacto_penal(brecha, velocidad, normal, parametros):
    """Fuerza del entorno sobre el punto de contacto. Brecha positiva en separación."""
    if brecha >= 0:
        return np.zeros(3)
    normal = np.asarray(normal, dtype=float)
    if not np.all(np.isfinite(normal)) or not np.isclose(np.linalg.norm(normal), 1.0):
        raise ValueError("La normal de contacto debe ser un vector unitario.")
    vn = np.dot(velocidad, normal)
    N = max(0., -parametros["rigidez_N_m"]*brecha
            - parametros["amortiguamiento_N_s_m"]*vn)
    tangente = velocidad - vn*normal
    rapidez = np.linalg.norm(tangente)
    if rapidez <= 1e-14:
        return N * normal
    return N * (normal - parametros["mu"]*np.tanh(rapidez/parametros["suavizado_m_s"])
                * tangente/rapidez)
