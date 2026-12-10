"""Interbloqueo de exposición para la ruta de inspección en el JS6300."""

from math import atan2, ceil, cos, hypot, sin

import numpy as np


def angulo(valor):
    return atan2(sin(valor), cos(valor))


class Supervisor:
    """Integra la lectura ROS y reserva la dosis de una retirada por los hitos."""

    def __init__(self, config, dosimetro):
        self.cfg = config["dosis"]
        self.dosimetro = dosimetro
        self.ruta = np.asarray(config["puntos"], dtype=float)
        if self.ruta.ndim != 2 or self.ruta.shape[1] != 3 or len(self.ruta) < 2:
            raise ValueError("Se requieren la base y al menos un hito (x, y, guiñada)")
        self.periodo = float(config["periodo_control_s"])
        limites = self.cfg["presupuesto_Gy"]
        self.limite = np.array([limites.get(nombre, limites["general"])
                                for nombre in dosimetro.nombres])
        if not np.all(np.isfinite(self.limite) & (self.limite > 0)):
            raise ValueError("Los presupuestos de simulación deben ser finitos y positivos")
        inicial = self.cfg.get("dosis_previa_Gy", {})
        self.acum = np.array([inicial.get(n, 0.0) for n in dosimetro.nombres], dtype=float)
        if not np.all(np.isfinite(self.acum) & (self.acum >= 0)):
            raise ValueError("La dosis previa debe ser finita y no negativa")
        self.acum_media = self.acum.copy()
        self.crucero, self.rapida = self.cfg["velocidades_m_s"]
        self.modo = "avance"
        self.indice = 1
        self.retorno = None
        self.motivo = ""
        self.inspeccion = False
        self.excedido = False
        self.t = None
        self.anterior = None
        self.anterior_media = None

    def coste(self, pose, metas, v, orientar=False):
        """Cuadratura espacial en aire más permanencia y rotación en los hitos."""
        x, y, z, yaw = pose
        poses = []
        tiempos = []
        for indice, (gx, gy, rumbo_final) in enumerate(metas):
            longitud = hypot(gx - x, gy - y)
            rumbo = atan2(gy - y, gx - x) if longitud > 0.008 else yaw
            cambios = [(yaw, rumbo, x, y)]
            if longitud > 0.008:
                cantidad = max(1, ceil(longitud / self.cfg["paso_perfil_m"]))
                for s in (np.arange(cantidad) + .5) / cantidad:
                    poses.append((x + s * (gx - x), y + s * (gy - y), z, rumbo))
                    tiempos.append(longitud / (cantidad * v * self.cfg["fraccion_velocidad_efectiva"]))
            if orientar and indice == len(metas) - 1:
                cambios.append((rumbo, rumbo_final, gx, gy))
            for desde, hasta, cx, cy in cambios:
                giro = angulo(hasta - desde)
                cantidad = max(1, ceil(abs(giro) / .30))
                poses.extend((cx, cy, z, desde + giro * s)
                             for s in (np.arange(cantidad) + .5) / cantidad)
                tiempos.extend([(abs(giro) / self.cfg["giro_estimado_rad_s"]
                                 + self.cfg["asentamiento_s"]) / cantidad] * cantidad)
            x, y, yaw = gx, gy, rumbo
        if not poses:
            return np.zeros_like(self.limite)
        tasas = self.dosimetro.tasas(poses)
        return np.asarray(tiempos) @ tasas

    def reserva(self, pose, metas, tasa):
        return self.cfg["factor_retorno"] * (
            self.coste(pose, metas, self.rapida, orientar=True)
            + self.cfg["espera_contingencia_s"] * tasa
        )

    def elegir_avance(self, pose, anteriores, meta):
        x, y, z, yaw = pose
        gx, gy, _ = meta
        d = hypot(gx - x, gy - y)
        fraccion = min(1., self.cfg["anticipacion_m"] / max(d, 1e-6))
        direccion = atan2(gy - y, gx - x)
        punto = x + fraccion*(gx - x), y + fraccion*(gy - y), direccion
        fina = (punto[0], punto[1], z, direccion)
        tasa_fina = self.dosimetro.tasas(fina)
        reserva = self.reserva(fina, anteriores, tasa_fina)
        previstos = [self.acum + self.coste(pose, [punto], v) + reserva
                     for v in (self.crucero, self.rapida)]
        u_lenta, u_rapida = (float(np.max(dosis / self.limite)) for dosis in previstos)
        permiso = np.isfinite(u_rapida) and u_rapida <= 1.
        v = self.crucero if u_lenta <= self.cfg["umbral_acelerar"] else self.rapida
        return permiso, v, (u_lenta if v == self.crucero else u_rapida), u_lenta, u_rapida

    def iniciar_retorno(self, anteriores, motivo):
        self.retorno = list(anteriores)
        self.modo = "retorno"
        self.motivo = motivo

    def actualizar(self, t_s, pose, v_m_s, w_rad_s, estado):
        tasas = np.asarray(estado.get("tasas_Gy_s"), dtype=float)
        nominal = np.asarray(estado.get("media_Gy_s"), dtype=float)
        dt = t_s if self.t is None else t_s - self.t
        valido = (
            tasas.shape == self.acum.shape and nominal.shape == self.acum.shape
            and np.all(np.isfinite(tasas) & (tasas >= 0))
            and np.all(np.isnan(nominal) | ((nominal >= 0) & (nominal <= tasas + 1e-15)))
            and np.isfinite(dt) and 0 <= dt <= 2.1*self.periodo
        )
        self.t = t_s
        self.prevision_lenta = self.prevision_rapida = np.nan
        if not valido:
            self.modo = "fin"
            self.motivo = "dosimetria_no_disponible"
            return self.salida(None, 0., 12, np.full_like(self.limite, np.nan),
                               np.full_like(self.limite, np.nan), np.nan)
        self.acum += dt * (tasas if self.anterior is None else np.maximum(tasas, self.anterior))
        # Esta suma usa únicamente intervalos con ambos extremos nativos.
        previa = nominal if self.anterior_media is None else self.anterior_media
        self.acum_media += dt * np.nan_to_num(.5*(nominal + previa), nan=0.)
        self.anterior = tasas.copy()
        self.anterior_media = nominal.copy()
        self.excedido |= bool(np.any(self.acum >= self.limite))
        x, y, _, yaw = pose
        if self.modo == "avance":
            gx, gy, _ = self.ruta[self.indice]
            if hypot(gx-x, gy-y) <= self.cfg["tolerancia_hito_m"]:
                if self.indice == len(self.ruta) - 1:
                    self.modo = "inspeccion"
                else:
                    self.indice += 1
        anteriores = list(reversed(self.ruta[:self.indice])) if self.retorno is None else self.retorno
        ret = self.reserva(pose, anteriores, tasas)
        prevista = float(np.max((self.acum + ret) / self.limite))

        if self.modo == "avance":
            meta = self.ruta[self.indice]
            decision = self.elegir_avance(pose, anteriores, meta)
            permiso, velocidad, prevista, self.prevision_lenta, self.prevision_rapida = decision
            if permiso:
                return self.salida(meta, velocidad, 1, tasas, ret, prevista)
            self.iniciar_retorno(anteriores, "reserva_insuficiente")
        elif self.modo == "inspeccion":
            meta = self.ruta[-1]
            inspeccion = self.coste(pose, [(x, y, meta[2])], self.rapida, orientar=True)
            prevista = float(np.max((self.acum + ret + inspeccion
                                      + self.cfg["espera_inspeccion_s"]*tasas) / self.limite))
            if estado.get("inspeccion_confirmada"):
                self.inspeccion = True
                self.iniciar_retorno(anteriores, "inspeccion_completada")
            elif not np.isfinite(prevista) or prevista > 1.:
                self.iniciar_retorno(anteriores, "reserva_insuficiente_inspeccion")
            else:
                return self.salida(meta, 0., 3, tasas, ret, prevista)

        if self.modo == "retorno":
            gx, gy, rumbo = self.retorno[0]
            if len(self.retorno) > 1 and hypot(gx-x, gy-y) <= self.cfg["tolerancia_hito_m"]:
                self.retorno.pop(0)
            if len(self.retorno) == 1:
                gx, gy, rumbo = self.retorno[0]
                if (hypot(gx-x, gy-y) <= self.cfg["tolerancia_base_m"] and
                        abs(angulo(rumbo-yaw)) <= .045 and abs(v_m_s) < .035 and abs(w_rad_s) < .075):
                    self.modo = "fin"
                    if self.excedido:
                        self.motivo = "exceso_registrado_al_retorno"
                    return self.salida(None, 0., 13 if self.excedido else 8,
                                       tasas, np.zeros_like(ret), float(np.max(self.acum/self.limite)))
            ret = self.reserva(pose, self.retorno, tasas)
            return self.salida(self.retorno[0], self.rapida, 5, tasas, ret,
                               float(np.max((self.acum + ret)/self.limite)))

        return self.salida(None, 0., 12, tasas, ret, prevista)

    def salida(self, meta, v, fase, tasas, reserva, prevista):
        margen = self.limite - self.acum - reserva
        restante = np.divide(margen, tasas, out=np.full_like(margen, np.inf),
                            where=tasas > 0.)
        limite = int(np.argmin(margen / self.limite)) if np.all(np.isfinite(margen)) else 0
        diagnostico = {
            "modo": self.modo, "motivo": self.motivo,
            "hito": self.indice, "inspeccion": int(self.inspeccion),
            "v_max_m_s": v, "utilizacion_prevista": prevista,
            "utilizacion_proximo_tramo_035": self.prevision_lenta,
            "utilizacion_proximo_tramo_046": self.prevision_rapida,
            "componente_margen_min": self.dosimetro.nombres[limite],
            "tiempo_restante_s": max(0., float(np.min(restante))) if np.all(np.isfinite(tasas)) else np.nan,
        }
        for i, nombre in enumerate(self.dosimetro.nombres):
            diagnostico[f"tasa_{nombre}_Gy_s"] = tasas[i]
            diagnostico[f"dosis_nativa_parcial_{nombre}_Gy"] = self.acum_media[i]
            diagnostico[f"cota_{nombre}_Gy"] = self.acum[i]
            diagnostico[f"retorno_{nombre}_Gy"] = reserva[i]
        return {"meta": tuple(meta) if meta is not None else None,
                "modo": self.modo, "v_max_m_s": v, "fase": fase,
                "acoplar_base": self.modo == "retorno" and len(self.retorno) == 1,
                "telemetria": diagnostico}
