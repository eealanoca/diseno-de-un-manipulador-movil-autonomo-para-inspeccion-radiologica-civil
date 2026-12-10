"""Cinemática de C0696. Las posiciones se expresan en metros y los ángulos en radianes."""

from dataclasses import dataclass
from math import acos, atan2, pi

import numpy as np
from scipy.optimize import least_squares

E_Z = np.array([0., 0., 1.])
E_PITCH = np.array([0., -1., 0.])


def rot_x(angulo):
    c, s = np.cos(angulo), np.sin(angulo)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(angulo):
    c, s = np.cos(angulo), np.sin(angulo)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(angulo):
    c, s = np.cos(angulo), np.sin(angulo)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def homog(R, p):
    T = np.eye(4, dtype=np.result_type(R, p))
    T[:3, :3], T[:3, 3] = R, p
    return T


def envolver(angulo):
    return (angulo + pi) % (2 * pi) - pi


@dataclass(frozen=True)
class Geometria:
    hombro: np.ndarray
    largos: np.ndarray
    limites: np.ndarray
    radio: float
    via: float
    g: float


def cadena(q, geo):
    """Orígenes y rotaciones físicas de base, giro, hombro, codo, muñeca."""
    q = np.asarray(q)
    dtype = np.result_type(q, np.float64)
    posiciones = np.empty((5, 3), dtype=dtype)
    rotaciones = np.empty((5, 3, 3), dtype=dtype)
    ejes = np.empty((5, 3), dtype=dtype)
    posiciones[0] = [q[0], q[1], 0]
    rotaciones[0] = rot_z(q[2])
    ejes[0] = E_Z
    desplazamientos = (geo.hombro, [0., 0., 0.], [geo.largos[0], 0., 0.],
                      [geo.largos[1], 0., 0.])
    for i, (offset, angulo) in enumerate(zip(desplazamientos, q[3:]), start=1):
        R = rotaciones[i-1]
        posiciones[i] = posiciones[i-1] + R @ offset
        ejes[i] = R @ (E_Z if i == 1 else E_PITCH)
        rotaciones[i] = R @ (rot_z(angulo) if i == 1 else rot_y(-angulo))
    return posiciones, rotaciones, ejes


def directa(q, geo):
    origen, R, _ = cadena(q, geo)
    return homog(R[-1], origen[-1] + R[-1][:, 0] * geo.largos[2])


def tablas_dh(geo):
    l1, l2, lt = geo.largos
    return (np.array([[0, pi/2, 0, 0], [l1, 0, 0, 0], [l2, 0, 0, 0], [lt, 0, 0, 0]]),
            np.array([[0, 0, 0, 0], [0, pi/2, 0, 0], [l1, 0, 0, 0], [l2, 0, 0, 0]]))


def directa_dh(q, geo, modificada=False):
    clasica, craig = tablas_dh(geo)
    T = homog(rot_z(q[2]), np.array([q[0], q[1], 0])) @ homog(np.eye(3), geo.hombro)
    for (a, alfa, d, desfase), angulo in zip(craig if modificada else clasica, q[3:]):
        giros = homog(rot_z(angulo + desfase), np.array([0, 0, d]))
        if modificada:
            T = T @ homog(rot_x(alfa), np.array([a, 0, 0])) @ giros
        else:
            T = T @ giros @ homog(rot_x(alfa), np.array([a, 0, 0]))
    tcp = [geo.largos[2], 0, 0] if modificada else [0, 0, 0]
    return T @ homog(rot_x(-pi/2), np.array(tcp))


def jacobiano_punto(punto, posiciones, ejes, ultimo=4):
    """Jacobiano geométrico en W, con orden velocidad lineal y después angular."""
    J = np.zeros((6, 7), dtype=posiciones.dtype)
    J[0, 0] = J[1, 1] = 1
    k = ultimo + 1
    J[:3, 2:2+k] = np.cross(ejes[:k], punto - posiciones[:k]).T
    J[3:, 2:2+k] = ejes[:k].T
    return J


def jacobiano(q, geo):
    p, R, ejes = cadena(q, geo)
    return jacobiano_punto(p[-1] + R[-1][:, 0] * geo.largos[2], p, ejes)


def tarea(q, geo):
    return np.r_[directa(q, geo)[:3, 3], np.sum(q[4:])]


def jacobiano_tarea(q, geo):
    return np.vstack((jacobiano(q, geo)[:3], [0, 0, 0, 0, 1, 1, 1]))


def inversa_analitica(base, punto_world, beta, geo, semilla=None):
    """Enumera ramas radiales y de codo admisibles por los límites de C0696."""
    punto = rot_z(-base[2]) @ (punto_world - np.r_[base[:2], 0.]) - geo.hombro
    rho = np.linalg.norm(punto[:2])
    yaw = atan2(punto[1], punto[0]) if rho > 1e-12 else (0. if semilla is None else semilla[0])
    l1, l2, lt = geo.largos
    z = punto[2] - lt * np.sin(beta)
    soluciones = []
    limites = np.asarray(geo.limites)
    for r, rumbo in ((rho, yaw), (-rho, yaw + pi)):
        x = r - lt*np.cos(beta)
        D = (x*x + z*z - l1*l1 - l2*l2) / (2*l1*l2)
        if not -1-1e-12 <= D <= 1+1e-12:
            continue
        for codo in (-acos(np.clip(D, -1, 1)), acos(np.clip(D, -1, 1))):
            hombro = atan2(z, x) - atan2(l2 * np.sin(codo), l1 + l2 * np.cos(codo))
            q = np.array([envolver(rumbo), envolver(hombro), codo,
                          envolver(beta - hombro - codo)])
            if np.all((q >= limites[:, 0]-1e-11) & (q <= limites[:, 1]+1e-11)):
                if not any(np.allclose(q, previo, atol=1e-10) for previo in soluciones):
                    soluciones.append(q)
    if semilla is not None:
        soluciones.sort(key=lambda q: np.linalg.norm(envolver(q-semilla)))
    return soluciones


def inversa_numerica(base, punto_world, beta, geo, semilla):
    """Mínimos cuadrados con caja articular y verificación de residuo."""
    meta = np.r_[punto_world, beta]
    escala = np.r_[np.ones(3), sum(geo.largos[:2])]
    inferior, superior = geo.limites.T

    def residual(q):
        error = tarea(np.r_[base, q], geo) - meta
        error[-1] = envolver(error[-1])
        return escala * error

    def derivada(q):
        return escala[:, None] * jacobiano_tarea(np.r_[base, q], geo)[:, 3:]

    resultado = least_squares(residual, np.clip(semilla, inferior, superior),
                              jac=derivada, bounds=(inferior, superior),
                              ftol=1e-13, xtol=1e-13, gtol=1e-13, max_nfev=150)
    if not resultado.success or np.linalg.norm(resultado.fun, ord=np.inf) > 1e-8:
        raise ValueError("La búsqueda numérica no resolvió la tarea dentro de los límites.")
    return resultado.x


def proyeccion(q, geo):
    """Q̇ = S ν, ν = [ω izquierda, ω derecha, cuatro velocidades articulares]."""
    r = geo.radio
    S = np.zeros((7, 6), dtype=np.result_type(np.asarray(q), np.float64))
    S[0, :2] = r*np.cos(q[2])/2
    S[1, :2] = r*np.sin(q[2])/2
    S[2, :2] = [-r/geo.via, r/geo.via]
    S[3:, 2:] = np.eye(4)
    return S


def deriva_proyeccion(q, nu, geo):
    v, w = geo.radio/2 * (nu[0]+nu[1]), geo.radio/geo.via*(nu[1]-nu[0])
    return v*w*np.array([-np.sin(q[2]), np.cos(q[2]), 0, 0, 0, 0, 0])


def ruedas_desde_uniciclo(v, w, geo):
    return np.array([v-w*geo.via/2, v+w*geo.via/2]) / geo.radio


def paso_base(base, ruedas, dt, geo):
    """Integración exacta de un arco con velocidades de rueda constantes."""
    v = geo.radio*np.sum(ruedas)/2
    w = geo.radio*(ruedas[1]-ruedas[0])/geo.via
    dpsi = w*dt
    d = v*dt*np.sinc(dpsi/(2*pi))
    rumbo = base[2] + dpsi/2
    return base + np.array([d*np.cos(rumbo), d*np.sin(rumbo), dpsi])


def indicadores_jacobiano(q, geo, movil=False):
    J = jacobiano_tarea(q, geo)
    J = J @ proyeccion(q, geo) if movil else J[:, 3:]
    J = np.r_[np.ones(3), sum(geo.largos[:2])][:, None] * J
    s = np.linalg.svd(J, compute_uv=False)
    rango = int(np.sum(s > 1e-10 * s[0]))
    return s, rango, float(np.prod(s))


def velocidad_redundante(q, objetivo, preferida, geo, amortiguamiento=0.0):
    """Solución de mínimos cuadrados más proyección exacta de la preferencia."""
    J = jacobiano_tarea(q, geo) @ proyeccion(q, geo)
    escala = np.r_[np.ones(3), sum(geo.largos[:2])]
    U, s, Vt = np.linalg.svd(escala[:, None]*J, full_matrices=True)
    rango = int(np.sum(s > 1e-10 * s[0]))
    valores = s[:rango]
    tarea_nu = Vt[:rango].T @ ((valores / (valores**2 + amortiguamiento**2))
                              * (U[:, :rango].T @ (escala * objetivo)))
    N = Vt[rango:].T @ Vt[rango:]
    return tarea_nu + N @ preferida, N
