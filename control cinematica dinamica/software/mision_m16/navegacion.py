"""Percepción frontal y seguimiento de metas del lazo M16."""

from math import atan2, cos, hypot, isfinite, pi, sin, tan

import numpy as np


def angulo(rad):
    return atan2(sin(rad), cos(rad))


def percepcion(scan, imagen, t_s):
    """Procesa las muestras nativas recientes con los umbrales de M14."""
    dt_lidar = t_s - segundos(scan.header.stamp) if scan is not None else float("inf")
    dt_rgb = t_s - segundos(imagen.header.stamp) if imagen is not None else float("inf")
    lidar_ok = scan is not None and -1e-8 <= dt_lidar <= 0.32 and len(scan.ranges) == 91
    rgb_ok = (
        imagen is not None and -1e-8 <= dt_rgb <= 0.43 and imagen.encoding == "rgb8"
        and (imagen.width, imagen.height, imagen.step) == (320, 192, 960)
        and len(imagen.data) == 320 * 192 * 3
    )
    rangos = np.asarray(scan.ranges, dtype=float) if lidar_ok else np.full(91, 4.0)
    cerca = np.isneginf(rangos) | ((rangos >= 0.) & (rangos <= .12))
    rangos = np.where(cerca, 0., np.where(np.isfinite(rangos) & (rangos > .12) & (rangos <= 4.), rangos, 4.))
    frente = float(np.min(rangos[38:53])) if lidar_ok else 0.0
    rumbo, pixeles, centro = segmentar_rgb(imagen) if rgb_ok else (0., 0, 0.)
    j = max(6, min(84, 45 + round(rumbo / (pi / 108))))
    candidatos = rangos[j - 5:j + 6]
    respaldo = np.count_nonzero((candidatos >= .55) & (candidatos < 1.21))
    return {
        "lidar_vigente": lidar_ok, "camara_vigente": rgb_ok,
        "edad_lidar_s": dt_lidar, "edad_camara_s": dt_rgb,
        "frente_m": frente, "rumbo_rad": rumbo, "pixeles": pixeles, "centro_px": centro,
        "rango_m": float(np.median(candidatos)), "respaldo": int(respaldo),
        "marcador_confirmado": lidar_ok and rgb_ok and pixeles > 0 and respaldo >= 5,
    }


def segmentar_rgb(imagen):
    rgb = np.frombuffer(imagen.data, dtype=np.uint8).reshape(192, 320, 3)
    r, g, b = np.moveaxis(rgb[15:153, 9:310].astype(np.int16), -1, 0)
    cian = (g > 112) & (b > 112) & (g - r > 45) & (b - r > 45)
    magenta = (r > 130) & (b > 100) & (r - g > 55) & (b - g > 35)
    f0, c0 = np.nonzero(cian)
    f1, c1 = np.nonzero(magenta)
    a, z = len(c0), len(c1)
    if min(a, z) < 15 or max(a, z) > 3 * min(a, z):
        return 0., 0, 0.
    if not 5 <= abs(c0.mean() - c1.mean()) <= 85 or abs(f0.mean() - f1.mean()) >= 14:
        return 0., 0, 0.
    centro = float((c0.mean() + c1.mean()) / 2 + 10)
    focal = 320 / (2 * tan(1.186823891 / 2))
    return -atan2(centro - 160.5, focal), a + z, centro


def segundos(sello):
    return sello.sec + sello.nanosec * 1e-9


class Navegacion:
    def __init__(self, periodo_s):
        self.periodo_s = periodo_s
        self.v_anterior = 0.
        self.detenido_s = 0.
        self.acoplamiento = False

    def consigna(self, plan, pose, observacion):
        """Entrega avance y giro. El límite de seguridad es independiente de la dosis."""
        modo = plan["modo"]
        if modo == "fin" or not observacion["lidar_vigente"]:
            self.v_anterior = 0.
            return 0., 0., False
        if modo == "inspeccion":
            rumbo = angulo(plan["meta"][2] - pose[3])
            if observacion["marcador_confirmado"] and abs(rumbo) <= .12:
                w = max(-.21, min(.21, 1.6 * observacion["rumbo_rad"]))
            else:
                w = max(-.63, min(.63, 2.2 * rumbo))
            self.v_anterior = 0.
            return 0., w, False

        x, y, yaw = plan["meta"]
        ex, ey = x - pose[0], y - pose[1]
        rho = hypot(ex, ey)
        frente = observacion["frente_m"]
        limite = plan["v_max_m_s"]
        if not isfinite(limite) or limite < 0:
            raise ValueError("Límite de velocidad inválido")
        v, w = 0., 0.
        acoplamiento = plan.get("acoplar_base", False)
        self.acoplamiento = acoplamiento and (rho < .024 or (self.acoplamiento and rho < .050))
        if self.acoplamiento:
            error = angulo(yaw - pose[3])
            w = max(-.63, min(.63, 2.2 * error))
            if abs(error) < .035:
                w = 0.
                axial = ex * cos(yaw) + ey * sin(yaw)
                v = max(-.035, min(.035, 1.8 * axial))
        else:
            error = angulo(atan2(ey, ex) - pose[3])
            w = max(-.63, min(.63, 2.8 * error))
            if abs(error) < .23:
                v = min(.46, .88 * rho) * max(0., 1. - abs(error) / .29)
        estaba_avanzando = v > .01
        if v > 0:
            v = min(v, max(0., .92 * (frente - .43)))
        if estaba_avanzando and frente <= .46:
            self.detenido_s += self.periodo_s
        else:
            self.detenido_s = 0.
        v = min(v, limite, max(0., self.v_anterior) + .55 * self.periodo_s)
        v = max(-limite, v)
        self.v_anterior = v
        return v, w, self.detenido_s >= 2.4
