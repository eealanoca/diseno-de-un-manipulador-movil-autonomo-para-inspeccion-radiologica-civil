#!/usr/bin/env python3
"""Planifica incrementos del brazo desde el TCP medido y coordina la pinza ideal."""

from argparse import ArgumentParser
from dataclasses import dataclass
import json
from math import ceil, cos, isfinite, sin
from pathlib import Path
import sys
from time import monotonic, sleep
from xml.etree import ElementTree

import numpy as np

SOFTWARE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SOFTWARE / "manipulacion_m26"))
from planificar_brazo import ESTUDIOS, datos_urdf, herramienta_dh, inversa_vertical
from politica_dqn import ACCIONES, DIRECCIONES, PASO_M, TOLERANCIA_M, PoliticaDQN

CASO_NOMINAL = ESTUDIOS / "js6300_m26"
URDF_NOMINAL = CASO_NOMINAL / "brazo/aether_brazo_m26.urdf"
PESOS_NOMINALES = CASO_NOMINAL / "pesos_dqn_m26.npz"
ESTACION_NOMINAL = CASO_NOMINAL / "brazo/escena.json"
PERIODO_S = .02
HORIZONTE_S = 33.
VEL_OBJETIVO_RAD_S = .39
ACEL_MAX_RAD_S2 = np.array((2.6, 4., 4., 4., 4., 4.))
TOLERANCIA_NODO_RAD = .004
VELOCIDAD_REPOSO_RAD_S = .025
TOLERANCIA_MEDICION_RAD = .008
TOLERANCIA_VELOCIDAD_RAD_S = .04
TOLERANCIA_ESTIBA_INICIAL_RAD = .02
MARCO_TRANSPORTE = (0, 3)
FASES = ("aproximar", "tomar", "levantar", "transferir", "depositar", "retirar", "estibar")


@dataclass
class Referencia:
    q_rad: np.ndarray
    qd_rad_s: np.ndarray
    qdd_rad_s2: np.ndarray
    pinza: bool
    terminado: bool
    proteccion: bool
    fase: str
    motivo: str
    tcp_medido_m: np.ndarray | None


@dataclass
class Tramo:
    inicio_s: float
    duracion_s: float
    q_inicio: np.ndarray
    q_fin: np.ndarray

    @property
    def fin_s(self):
        return self.inicio_s + self.duracion_s

    def evaluar(self, t_s):
        u = np.clip((t_s - self.inicio_s) / self.duracion_s, 0., 1.)
        escala = self.duracion_s
        diferencia = self.q_fin - self.q_inicio
        s = u**3 * (10. + u * (-15. + 6. * u))
        sd = 30. * u**2 * (1. - u)**2 / escala
        sdd = 60. * u * (1. - u) * (1. - 2. * u) / escala**2
        return self.q_inicio + diferencia * s, diferencia * sd, diferencia * sdd


class PlanificadorBrazo:
    """Subtramos articulares acotados, con avance y transición confirmados por medición."""

    def __init__(self, urdf=URDF_NOMINAL, pesos=PESOS_NOMINALES, estacion=ESTACION_NOMINAL,
                 periodo_s=PERIODO_S, horizonte_s=HORIZONTE_S):
        if not (isfinite(periodo_s) and isfinite(horizonte_s) and 0 < periodo_s < horizonte_s):
            raise ValueError("El período debe ser positivo y menor que el horizonte articular.")
        self.periodo_s, self.horizonte_s = periodo_s, horizonte_s
        self.datos, self.limites = datos_urdf(ElementTree.parse(urdf).getroot())
        self.politica = PoliticaDQN(pesos)
        with Path(estacion).open(encoding="utf-8") as archivo:
            escena = json.load(archivo)
        self.estiba = np.asarray(escena["estiba_rad"], dtype=float)
        self.hitos_mundo = np.asarray(escena["hitos_mundo_m"], dtype=float)[1:8]
        self._definir_hitos(np.asarray(escena["puntos_locales_m"], dtype=float)[1:8])
        self.marco_fijado = False
        self.fase = -1
        self.pinza = self.terminado = self.proteccion = False
        self.motivo = ""
        self.tramo = None
        self.ultima_q_ref = self.estiba.copy()
        self.ultimo_t_s = None
        self.tcp_medido = None
        self.decision = None
        self.cambios_pinza = []
        self.n_decisiones = 0

    def fijar_marco_estacion(self, pose_base_m_rad):
        """Congela al inicio la transformación de los hitos fijos de la instalación."""
        if self.marco_fijado or self.ultimo_t_s is not None:
            raise RuntimeError("El marco de la estación ya se fijó.")
        pose = np.asarray(pose_base_m_rad, dtype=float)
        if pose.shape != (4,) or not np.isfinite(pose).all():
            raise ValueError("La pose base debe contener tres coordenadas y una guiñada finitas.")
        x, y, z, yaw = pose
        c, s = cos(yaw), sin(yaw)
        giro = np.array(((c, -s, 0.), (s, c, 0.), (0., 0., 1.)))
        self._definir_hitos((self.hitos_mundo - [x, y, z]) @ giro)
        self.marco_fijado = True

    def _definir_hitos(self, puntos):
        if puntos.shape != (7, 3) or not np.isfinite(puntos).all():
            raise ValueError("La estación requiere siete puntos cartesianos finitos.")
        self.q_lanzamiento = inversa_vertical(puntos[0], self.datos, self.limites)
        for objetivo in puntos[1:]:
            inversa_vertical(objetivo, self.datos, self.limites)
        self.hitos = puntos[1:]

    def _iniciar_tramo(self, t_s, q_fin, q_medido):
        q_inicio = self.ultima_q_ref.copy()
        if self.n_decisiones == 0 and self.fase == -1:
            q_inicio = q_medido.copy()
        dq = np.abs(q_fin - q_inicio)
        # Máximos analíticos de s'(u) y |s''(u)| en [0, 1].
        v_lim = np.minimum(self.limites[:, 3], VEL_OBJETIVO_RAD_S)
        t_v = float(np.max(1.875 * dq / v_lim))
        t_a = float(np.max(np.sqrt((10. / np.sqrt(3.)) * dq / ACEL_MAX_RAD_S2)))
        escala = 1.15 if self.fase == 0 else 1.
        duracion = self.periodo_s * ceil(escala * max(.12, t_v, t_a) / self.periodo_s)
        self.tramo = Tramo(t_s, duracion, q_inicio, q_fin)

    def _evaluar(self, t_s):
        if self.tramo is None:
            q, qd, qdd = self.ultima_q_ref.copy(), np.zeros(6), np.zeros(6)
        else:
            q, qd, qdd = self.tramo.evaluar(t_s)
            self.ultima_q_ref = q.copy()
        fase = "desplegar" if self.fase < 0 else FASES[self.fase]
        return Referencia(q, qd, qdd, self.pinza, self.terminado, self.proteccion,
                          fase, self.motivo, self.tcp_medido)

    def _proteger(self, motivo, q=None):
        if not self.proteccion:
            self.tramo = None
            if q is not None:
                self.ultima_q_ref = np.clip(q, self.limites[:, 0], self.limites[:, 1])
            self.proteccion = True
            self.motivo = motivo

    def _elegir(self, t_s):
        punto = self.tcp_medido
        meta = self.hitos[self.fase]
        error = meta - punto
        candidatas = [None] * len(ACCIONES)
        for accion, direccion in enumerate(DIRECCIONES):
            if self.fase not in MARCO_TRANSPORTE and accion < 4:
                continue
            proyeccion = float(error @ direccion)
            if proyeccion <= TOLERANCIA_M:
                continue
            siguiente = punto + min(PASO_M, proyeccion) * direccion
            try:
                candidatas[accion] = inversa_vertical(siguiente, self.datos, self.limites)
            except (ValueError, AssertionError):
                continue
        permitidas = np.array([c is not None for c in candidatas])
        if not permitidas.any():
            return None
        accion, valores = self.politica.elegir(error, self.fase, permitidas)
        self.n_decisiones += 1
        self.decision = {
            "t_s": t_s, "fase": FASES[self.fase], "tcp_medido_m": punto.tolist(),
            "hito_m": meta.tolist(), "mascara": permitidas.tolist(),
            "accion": ACCIONES[accion], "valores_q": valores.tolist(),
        }
        return candidatas[accion]

    def actualizar(self, t_s, q_rad, qd_rad_s, permiso=True):
        """Una muestra por período. Al fallar un permiso queda bloqueado el avance."""
        self.decision = None
        q, qd = np.asarray(q_rad, float), np.asarray(qd_rad_s, float)
        valida = q.shape == qd.shape == (6,) and np.isfinite(q).all() and np.isfinite(qd).all()
        if valida:
            posicion_dentro = (
                (q >= self.limites[:, 0] - TOLERANCIA_MEDICION_RAD)
                & (q <= self.limites[:, 1] + TOLERANCIA_MEDICION_RAD)
            ).all()
            self.tcp_medido = herramienta_dh(q, self.datos)[0] if posicion_dentro else self.tcp_medido
        else:
            posicion_dentro = False
        if self.proteccion or self.terminado:
            return self._evaluar(t_s)
        if not valida or not posicion_dentro:
            self._proteger("estado_articular_invalido")
        elif not permiso:
            self._proteger("permiso_revocado", q)
        elif (np.abs(qd) > self.limites[:, 3] + TOLERANCIA_VELOCIDAD_RAD_S).any():
            self._proteger("velocidad_articular_fuera_de_limite", q)
        elif not isfinite(t_s) or (self.ultimo_t_s is not None and
                                  abs(t_s - self.ultimo_t_s - self.periodo_s) > 1.e-7):
            self._proteger("reloj_articular_invalido", q)
        elif t_s >= self.horizonte_s:
            self._proteger("horizonte_articular_agotado", q)
        elif self.ultimo_t_s is None and (
            np.max(abs(q - self.estiba)) > TOLERANCIA_ESTIBA_INICIAL_RAD
            or np.max(abs(qd)) > VELOCIDAD_REPOSO_RAD_S
        ):
            self._proteger("estiba_inicial_fuera_de_tolerancia", q)
        if self.proteccion:
            return self._evaluar(t_s)
        self.ultimo_t_s = t_s

        if self.tramo is not None:
            if t_s < self.tramo.fin_s - 1.e-8:
                return self._evaluar(t_s)
            reposo = np.max(abs(qd)) <= VELOCIDAD_REPOSO_RAD_S
            if np.max(abs(q - self.tramo.q_fin)) > TOLERANCIA_NODO_RAD or not reposo:
                if t_s - self.tramo.fin_s > 1.:
                    self._proteger("seguimiento_articular_fuera_de_tolerancia", q)
                return self._evaluar(t_s)
            self.ultima_q_ref = self.tramo.q_fin.copy()
            self.tramo = None
            if self.fase == -1:
                self.fase = 0

        while 0 <= self.fase < len(self.hitos):
            if np.max(np.abs(self.hitos[self.fase] - self.tcp_medido)) > TOLERANCIA_M:
                candidata = self._elegir(t_s)
                if candidata is None:
                    self._proteger("sin_accion_cartesiana_admisible", q)
                else:
                    self._iniciar_tramo(t_s, candidata, q)
                return self._evaluar(t_s)
            if self.fase in (1, 4):
                self.pinza = self.fase == 1
                self.cambios_pinza.append({
                    "t_s": t_s, "pinza": self.pinza, "tcp_m": self.tcp_medido.tolist(),
                })
            self.fase += 1

        if self.fase == len(self.hitos):
            if np.max(abs(q - self.estiba)) <= TOLERANCIA_NODO_RAD:
                self.terminado = True
                self.motivo = "transferencia_y_estiba_confirmadas"
            else:
                self._iniciar_tramo(t_s, self.estiba.copy(), q)
        else:
            self._iniciar_tramo(t_s, self.q_lanzamiento.copy(), q)
        return self._evaluar(t_s)


def publicar(ruta, texto):
    temporal = ruta.with_name("." + ruta.name + ".nuevo")
    temporal.write_text(texto, encoding="utf-8")
    temporal.replace(ruta)


def leer_fila(archivo):
    try:
        datos = np.array([float(v) for v in archivo.read_text(encoding="utf-8").strip().split(",")])
    except (FileNotFoundError, ValueError):
        return None
    if datos.shape != (14,) or not np.isfinite(datos[:2]).all() or datos[0] != int(datos[0]):
        return None
    return datos


def leer_permiso(archivo):
    try:
        permiso = json.loads(archivo.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return 0, True, None
    except json.JSONDecodeError:
        return 0, False, None
    if not isinstance(permiso, dict):
        return 0, False, None
    paso = permiso.get("hasta_paso")
    habilitado = permiso.get("permiso")
    if type(paso) is not int or paso < 0 or type(habilitado) is not bool:
        return 0, False, None
    return paso, habilitado, permiso.get("pose_base_m_rad")


def servir_brazo(planificador, carpeta, supervisado=False, espera_s=90.):
    """Intercambia una única fila atómica por muestra y conserva la traza de decisión."""
    carpeta.mkdir(parents=True, exist_ok=True)
    estado = carpeta / "estado_brazo.csv"
    referencia = carpeta / "referencia_brazo.csv"
    acuse = carpeta / "acuse_brazo.json"
    permiso = carpeta / "permiso_brazo.json"
    if any(archivo.exists() for archivo in (referencia, acuse, carpeta / "decisiones_en_linea.jsonl")):
        raise FileExistsError("Use un directorio nuevo para el intercambio del brazo.")
    publicar(carpeta / "planificador_listo.txt", "listo\n")
    ultimo = 0
    limite = monotonic() + espera_s
    with (carpeta / "decisiones_en_linea.jsonl").open("w", encoding="utf-8") as traza:
        while monotonic() < limite:
            medicion = leer_fila(estado)
            hasta, habilitado, pose = leer_permiso(permiso) if supervisado else (ultimo + 1, True, None)
            if medicion is None or medicion[0] <= ultimo or (habilitado and medicion[0] > hasta):
                sleep(.001)
                continue
            paso, t_s = int(medicion[0]), float(medicion[1])
            if ultimo == 0 and habilitado and pose is not None:
                try:
                    planificador.fijar_marco_estacion(pose)
                except (TypeError, ValueError, AssertionError):
                    planificador._proteger("estacion_fuera_de_alcance")
            r = planificador.actualizar(t_s, medicion[2:8], medicion[8:], habilitado and paso == ultimo + 1)
            valores = [paso, t_s, *r.q_rad, *r.qd_rad_s, *r.qdd_rad_s2,
                       int(r.pinza), int(r.terminado), int(r.proteccion)]
            publicar(referencia, ",".join(f"{valor:.16g}" for valor in valores) + "\n")
            muestra = dict(paso=paso, t_s=t_s, terminado=r.terminado, proteccion=r.proteccion,
                           pinza=int(r.pinza), fase=r.fase, motivo=r.motivo,
                           q_rad=medicion[2:8].tolist() if np.isfinite(medicion[2:8]).all() else None,
                           qd_rad_s=medicion[8:].tolist() if np.isfinite(medicion[8:]).all() else None,
                           tcp_medido_m=None if r.tcp_medido_m is None else r.tcp_medido_m.tolist())
            publicar(acuse, json.dumps(muestra, ensure_ascii=False, allow_nan=False) + "\n")
            if planificador.decision is not None:
                traza.write(json.dumps(dict(paso=paso, **planificador.decision), ensure_ascii=False) + "\n")
                traza.flush()
            ultimo = paso
            limite = monotonic() + espera_s
            if r.terminado or r.proteccion:
                resumen = dict(muestra, decisiones=planificador.n_decisiones,
                               cambios_pinza=planificador.cambios_pinza)
                publicar(carpeta / "resultado_planificador_brazo.json",
                         json.dumps(resumen, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
                return
    raise TimeoutError("No se recibió una nueva muestra autorizada del brazo.")


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("carpeta", type=Path)
    parser.add_argument("--urdf", type=Path, default=URDF_NOMINAL)
    parser.add_argument("--pesos", type=Path, default=PESOS_NOMINALES)
    parser.add_argument("--estacion", type=Path, default=ESTACION_NOMINAL)
    parser.add_argument("--horizonte", type=float, default=HORIZONTE_S)
    parser.add_argument("--espera", type=float, default=90.)
    parser.add_argument("--supervisado", action="store_true")
    args = parser.parse_args()
    planificador = PlanificadorBrazo(args.urdf, args.pesos, args.estacion, horizonte_s=args.horizonte)
    servir_brazo(planificador, args.carpeta, args.supervisado, args.espera)


if __name__ == "__main__":
    main()
