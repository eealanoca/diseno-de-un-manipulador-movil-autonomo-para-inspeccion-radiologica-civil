"""Planifica con el LiDAR y el dosímetro antes de aplicar el mando Simulink."""

import argparse
from collections import deque
import importlib.util
import json
from math import isfinite
import os
from pathlib import Path
import sys
from time import monotonic, sleep

import numpy as np

from planificador import SupervisorRuta


raiz = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(raiz / "mision_m17"))
especificacion = importlib.util.spec_from_file_location("aether_m17", raiz / "mision_m17/nodo_ros.py")
m17 = importlib.util.module_from_spec(especificacion)
especificacion.loader.exec_module(m17)


class Actuacion:
    def __init__(self, directorio):
        self.directorio = directorio
        self.paso = 0

    def aplicar(self, t, v, w, limite, permiso, terminal):
        self.paso += 1
        entrada = (self.paso, t, v, w, limite, .63, int(permiso), int(terminal))
        temporal = self.directorio / "solicitud.tmp"
        temporal.write_text(",".join(str(x) for x in entrada) + "\n", encoding="ascii")
        temporal.replace(self.directorio / "solicitud.csv")
        respuesta = self.directorio / "respuesta.csv"
        hasta = monotonic() + 2.5
        while monotonic() < hasta:
            try:
                dato = respuesta.read_text(encoding="ascii")
            except FileNotFoundError:
                dato = ""
            if dato:
                leida = tuple(float(x) for x in dato.strip().split(","))
                n, sello, aplicada_v, aplicada_w = leida
                if n == self.paso:
                    if (not all(isfinite(x) for x in leida) or abs(t - sello) > 1e-9
                            or abs(aplicada_v) > limite + 1e-10 or abs(aplicada_w) > .63 + 1e-10
                            or (not permiso or terminal) and hay_movimiento(aplicada_v, aplicada_w)):
                        raise ValueError("Respuesta de actuación incoherente")
                    return aplicada_v, aplicada_w
            sleep(.002)
        raise TimeoutError("Simulink no confirmó el ciclo")


def hay_movimiento(v, w):
    return abs(v) > 1e-10 or abs(w) > 1e-10


def meta_local(linea, rumbo, malla):
    """Mantiene los vértices del desvío y prescinde de segmentos muy cortos."""
    k = 1
    while (k < len(linea) - 1 and np.linalg.norm(linea[k] - linea[0]) < .11
           and malla.libre_segmento(linea[0], linea[k+1])):
        k += 1
    return *tuple(linea[k]), rumbo


class ControlRuta(m17.Control):
    def __init__(self, configuracion, mapa, piloto):
        super().__init__(configuracion, mapa, piloto)
        self.supervisor = SupervisorRuta(configuracion, mapa, Path(configuracion["mundo"]))
        self.poses = deque(maxlen=12)
        self.referencia_gamma = m17.RespuestaGamma(self.instrumento)
        self.referencias = deque(maxlen=12)
        directo = os.environ.get("AETHER_M20_DIRECTO") == "1"
        self.actuacion = None if directo or piloto else Actuacion(Path("simulink_lazo"))

    def recibir_odom(self, odom):
        t = m17.segundos(odom.header.stamp)
        if self.poses and t <= self.poses[-1][0]:
            return
        super().recibir_odom(odom)
        pose = m17.pose_gazebo(odom)
        self.poses.append((t, *pose))
        tasa = float(self.mapa.medir(pose).cota_Gy_s[0])
        lectura = self.referencia_gamma.actualizar(t, tasa)
        if lectura is not None:
            self.referencias.append((lectura.t_s, self.referencia_gamma.valor))

    def observar_lidar(self, pose, sello):
        self.supervisor.malla.observar(pose, self.scan.ranges, sello)

    def planificar(self, t, pose, v, w, estado, muestra, valor, vigente, estado_lectura):
        supervisor = self.supervisor
        if estado["lidar_vigente"]:
            sello = m17.segundos(self.scan.header.stamp)
            poses = np.array(self.poses)
            poses[:, 4] = np.unwrap(poses[:, 4])
            anterior = tuple(np.interp(sello, poses[:, 0], eje) for eje in poses[:, 1:].T)
            self.observar_lidar(anterior, sello)
        supervisor.local, supervisor.alternativas, supervisor.bloqueo = None, [], False
        sello_lectura = self.lectura[0] if vigente else -1.
        referencia = next((r for s, r in reversed(self.referencias) if abs(s-sello_lectura) < 1e-8), np.nan)
        if vigente and isfinite(referencia) and referencia > 0:
            supervisor.correccion = max(1., valor / referencia)
        plan, origen = super().planificar(t, pose, v, w, estado, muestra, valor, vigente, estado_lectura)
        if supervisor.bloqueo and plan["modo"] in ("retorno", "fin") and supervisor.motivo == "reserva_insuficiente":
            supervisor.motivo = "interferencia_sin_paso"
            plan["telemetria"]["motivo"] = supervisor.motivo

        if plan["modo"] == "avance" and supervisor.local is not None:
            nombre, linea = supervisor.local
            plan["meta"] = meta_local(linea, plan["meta"][2], supervisor.malla)
        elif plan["modo"] == "retorno":
            objetivo = plan["meta"]
            linea = supervisor.malla.trayecto(np.asarray(pose[:2]), np.asarray(objetivo[:2]))
            uso = plan["telemetria"]["utilizacion_prevista"]
            if linea is None or not isfinite(uso) or uso > 1.:
                motivo = "regreso_sin_paso" if linea is None else "margen_retorno_insuficiente"
                diagnostico = plan["telemetria"]
                plan = self.parada(motivo)
                plan["telemetria"] = {**diagnostico, **plan["telemetria"]}
            else:
                supervisor.local = "retorno", linea
                plan["meta"] = meta_local(linea, objetivo[2], supervisor.malla)
                plan["acoplar_base"] &= len(linea) == 2
        plan["telemetria"].update(supervisor.telemetria_ruta())
        if supervisor.local is not None:
            plan["telemetria"]["trayectoria_m20"] = json.dumps(supervisor.local[1].tolist())
        return plan, origen

    def aplicar_orden(self, t, plan, v, w):
        traza = plan["telemetria"]
        traza.update(v_solicitada_m20=v, w_solicitada_m20=w, simulink_m20=0)
        if self.actuacion is None:
            return v, w
        fase = plan["fase"]
        try:
            orden = self.actuacion.aplicar(t, v, w, plan["v_max_m_s"], fase < 7, fase >= 8)
        except (ValueError, OSError, TimeoutError) as error:
            self.get_logger().error(str(error))
            plan.update(fase=14, modo="fin", meta=None, v_max_m_s=0.)
            traza["motivo"] = "actuacion_sin_confirmacion"
            return 0., 0.
        traza.update(simulink_m20=1, ciclo_simulink_m20=self.actuacion.paso)
        return orden


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--piloto-dds", action="store_true")
    args = parser.parse_args()
    cfg = json.loads(Path("parametros.json").read_text())
    campo = Path("/aether") / cfg["campo_openmc"]
    dosis = cfg["dosis"]
    mapa = m17.Dosimetro(campo, k_sigma=dosis["k_sigma"],
                         tasa_sin_soporte_Gy_s=dosis["tasa_sin_soporte_Gy_s"])
    mapa.offsets_m[0] = cfg["instrumento"]["xyz_m"]
    m17.init()
    sensor = m17.Sensor(cfg["instrumento"], mapa)
    controlador = ControlRuta(cfg, mapa, args.piloto_dds)
    ejecutor = m17.SingleThreadedExecutor()
    ejecutor.add_node(sensor)
    ejecutor.add_node(controlador)
    Path("node_m17_listo.txt").write_text("Nodos M20 listos.\n")
    try:
        while not controlador.terminado:
            ejecutor.spin_once(timeout_sec=.1)
    except (KeyboardInterrupt, m17.ExternalShutdownException):
        pass
    finally:
        controlador.guardar()
        ejecutor.shutdown()
        sensor.destroy_node()
        controlador.destroy_node()
        m17.try_shutdown()


if __name__ == "__main__":
    main()
