"""Emulación del monitor comercial y decisión en lazo cerrado ROS 2 M17."""

import argparse
import csv
import json
from math import atan2, isfinite
from pathlib import Path
import sys
from time import monotonic

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy import init, ok, try_shutdown
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float64MultiArray

from sensor import RespuestaGamma, tasa_sonda_mapa

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m16"))
from dosimetro import Dosimetro
from navegacion import Navegacion, percepcion, segundos
from supervisor import Supervisor

PLANTA = "/aether/m13/"
DOSIMETRO = "/aether/m17/dosimetro"
VALIDAS = {"operativo", "bajo_rango"}


def pose_gazebo(odom):
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    yaw = atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    return p.x, p.y, p.z, yaw


class Sensor(Node):
    """Publica una lectura H*(10) fechada, con rango y estado separados."""

    def __init__(self, config, mapa):
        super().__init__("dosimetro_comercial_m17")
        self.tipo = config["modelo"]
        self.unidad = config["unidad"]
        self.respuesta = RespuestaGamma(config)
        self.perdida = config.get("perdida_desde_s")
        self.reconexion = config.get("perdida_hasta_s", np.inf)
        self.saturacion = config.get("saturacion_desde_s")
        self.saturacion_entrada = config.get("saturacion_entrada_Sv_h")
        if self.perdida is not None and not self.reconexion > self.perdida:
            raise ValueError("La reconexión debe ser posterior a la pérdida")
        if self.saturacion is not None and not (
                isfinite(self.saturacion_entrada) and self.saturacion_entrada > self.respuesta.maximo):
            raise ValueError("El estímulo de saturación debe superar el alcance de la sonda")
        self.mapa = mapa
        self.ultimo = -np.inf
        self.publicador = self.create_publisher(DiagnosticArray, DOSIMETRO, 10)
        self.create_subscription(Odometry, PLANTA + "odom", self.muestrear, 10)

    def muestrear(self, odom):
        t = segundos(odom.header.stamp)
        if t <= self.ultimo:
            return
        self.ultimo = t
        tasa = tasa_sonda_mapa(self.mapa, pose_gazebo(odom))
        if self.saturacion is not None and t + 1e-9 >= self.saturacion:
            tasa = self.saturacion_entrada / self.respuesta.factor
        lectura = self.respuesta.actualizar(t, tasa)
        if lectura is None or (self.perdida is not None
                and self.perdida <= t + 1e-9 < self.reconexion):
            return
        msg = DiagnosticArray()
        msg.header.stamp = odom.header.stamp
        msg.header.frame_id = "dosimetro_link"
        msg.status = [DiagnosticStatus(
            name="tasa_gamma",
            level=DiagnosticStatus.OK if lectura.estado == "operativo" else
                DiagnosticStatus.WARN if lectura.estado == "bajo_rango" else DiagnosticStatus.ERROR,
            hardware_id=self.tipo,
            message=lectura.estado,
            values=[
                KeyValue(key="unidad", value=self.unidad),
                KeyValue(key="indicacion", value="" if lectura.indicador is None else str(lectura.indicador)),
            ],
        )]
        self.publicador.publish(msg)


class Control(Node):
    def __init__(self, config, mapa, piloto=False):
        super().__init__("supervisor_radiologico_m17")
        self.instrumento = config["instrumento"]
        self.mapa = mapa
        self.supervisor = Supervisor(config, mapa)
        self.periodo = config["periodo_control_s"]
        self.navegacion = Navegacion(self.periodo)
        self.horizonte = config.get("horizonte_s", 200)
        self.piloto = piloto
        self.odom = self.scan = self.rgb = self.lectura = None
        self.ultimo = -np.inf
        self.caducidad = float(self.instrumento["caducidad_s"])
        self.factor = float(self.instrumento["factor_GySi_a_indicacion"])
        self.filas = []
        self.espera = 0.
        self.terminado = False
        self.fallo_dosimetro_s = None
        self.modo_anterior = None
        self.inspeccion_desde = None
        self.acumulada_sv = 0.
        self.tasa_anterior = None
        self.publicador = self.create_publisher(Float64MultiArray, PLANTA + "consigna_simulink", 10)
        self.create_subscription(Odometry, PLANTA + "odom", self.recibir_odom, 10)
        self.create_subscription(LaserScan, PLANTA + "scan", self.recibir_scan, 10)
        self.create_subscription(Image, PLANTA + "camera/image_raw", self.recibir_rgb, 10)
        self.create_subscription(DiagnosticArray, DOSIMETRO, self.recibir_dosis, 10)
        self.create_timer(.01, self.decidir)

    def recibir_odom(self, odom):
        if self.odom is None or segundos(odom.header.stamp) > segundos(self.odom.header.stamp):
            self.odom = odom
            self.espera = monotonic() + .12

    def recibir_scan(self, scan):
        self.scan = scan

    def recibir_rgb(self, imagen):
        self.rgb = imagen

    def recibir_dosis(self, msg):
        if msg.header.frame_id != "dosimetro_link" or len(msg.status) != 1:
            return
        status = msg.status[0]
        if status.name != "tasa_gamma" or status.hardware_id != self.instrumento["modelo"]:
            return
        campos = {campo.key: campo.value for campo in status.values}
        if campos.get("unidad") != self.instrumento["unidad"]:
            return
        sello = segundos(msg.header.stamp)
        if self.lectura is None or sello > self.lectura[0]:
            valor = campos.get("indicacion")
            try:
                tasa = float(valor) if valor else None
            except ValueError:
                tasa = None
            self.lectura = sello, tasa, status.message

    def inspeccion(self, t, v, w, estado):
        presente = (
            self.modo_anterior == "inspeccion" and estado["marcador_confirmado"]
            and abs(estado["rumbo_rad"]) < .05 and abs(v) <= .018 and abs(w) <= .04
        )
        if not presente:
            self.inspeccion_desde = None
        elif self.inspeccion_desde is None:
            self.inspeccion_desde = t
        return self.inspeccion_desde is not None and t-self.inspeccion_desde >= 2.-1e-8

    def vigencia(self, t):
        if self.lectura is None:
            return None, np.inf, None, "sin_lectura", False
        sello, valor, estado = self.lectura
        edad = t-sello
        if not -1e-9 <= edad <= self.caducidad+1e-9:
            return sello, edad, valor, "vencido", False
        dentro = (valor is not None and isfinite(valor)
                  and self.instrumento["minimo"] <= valor <= self.instrumento["maximo"])
        return sello, edad, valor, estado, estado in VALIDAS and dentro

    def parada(self, motivo, fase=12):
        return {
            "fase": fase, "modo": "fin", "meta": None, "v_max_m_s": 0.,
            "telemetria": {"motivo": motivo, "inspeccion": int(self.supervisor.inspeccion)},
        }

    def planificar(self, t, pose, v, w, estado, muestra, valor, vigente, estado_lectura):
        tasas = muestra.cota_Gy_s.copy()
        if not np.all(np.isfinite(tasas)):
            return self.parada("campo_sin_cobertura"), "sin_estimacion"
        inicio_fallo = not vigente and self.fallo_dosimetro_s is None
        if inicio_fallo:
            self.fallo_dosimetro_s = t
            if self.supervisor.t is None:
                return self.parada("sin_lectura_en_base"), "sin_lectura"
            metas = self.supervisor.retorno
            if metas is None:
                metas = list(reversed(self.supervisor.ruta[:self.supervisor.indice]))
            reserva = self.supervisor.reserva(pose, metas, tasas)
            tramo_deteccion = np.maximum(self.supervisor.anterior, tasas)*(2.*self.periodo)
            if (not estado["lidar_vigente"] or not np.all(np.isfinite(reserva))
                    or np.any(self.supervisor.acum + tramo_deteccion + reserva > self.supervisor.limite)):
                return self.parada("sin_reserva_retorno"), "mapa_sin_permiso"
            motivo = "retirada_saturacion" if estado_lectura == "saturado" else "retirada_lectura_perdida"
            self.supervisor.iniciar_retorno(metas, motivo)
        if self.fallo_dosimetro_s is None:
            # La indicación solo aumenta la cota local de la sonda; sus unidades son distintas.
            tasas[0] = max(tasas[0], valor/self.factor)
            origen = "instrumento_mapa"
        else:
            origen = "mapa_retirada"
            estado["inspeccion_confirmada"] = False
            if not estado["lidar_vigente"]:
                return self.parada("lidar_invalido_en_retirada"), origen
        estado.update(tasas_Gy_s=tasas, media_Gy_s=muestra.media_Gy_s)
        plan = self.supervisor.actualizar(t, pose, v, w, estado)
        if self.fallo_dosimetro_s is not None and plan["modo"] == "retorno":
            prevista = plan["telemetria"]["utilizacion_prevista"]
            if not isfinite(prevista) or prevista > 1.:
                plan.update(fase=12, modo="fin", meta=None, v_max_m_s=0.)
                plan["telemetria"]["motivo"] = "margen_retorno_insuficiente"
        if inicio_fallo and plan["modo"] == "retorno":
            # Primer ciclo sin orden de avance mientras se enclava la retirada.
            plan.update(fase=7, v_max_m_s=0.)
        return plan, origen

    def aplicar_orden(self, t, plan, v, w):
        return v, w

    def decidir(self):
        if self.terminado or self.odom is None:
            return
        t = segundos(self.odom.header.stamp)
        if t <= self.ultimo:
            return
        estado = percepcion(self.scan, self.rgb, t)
        sello, edad, valor, sensor_estado, vigente = self.vigencia(t)
        debe_actualizar = sello is None or edad+1e-9 >= self.instrumento["periodo_s"]
        if monotonic() < self.espera and (
                not estado["lidar_vigente"] or not estado["camara_vigente"]
                or (debe_actualizar and self.fallo_dosimetro_s is None)):
            return

        pose = pose_gazebo(self.odom)
        v = self.odom.twist.twist.linear.x
        w = self.odom.twist.twist.angular.z
        estado["inspeccion_confirmada"] = self.inspeccion(t, v, w, estado)
        muestra = self.mapa.medir(pose)
        if self.piloto:
            plan = {"fase": 8 if t >= 3. else 1, "modo": "piloto", "meta": None,
                    "v_max_m_s": 0., "telemetria": {"motivo":"piloto"}}
            orden_v, orden_w, origen = 0., 0., "piloto"
        else:
            plan, origen = self.planificar(t, pose, v, w, estado, muestra, valor, vigente, sensor_estado)
            if plan["fase"] == 7:
                orden_v = orden_w = 0.
                self.navegacion.v_anterior = 0.
            else:
                orden_v, orden_w, bloqueado = self.navegacion.consigna(plan, pose, estado)
                if bloqueado and plan["fase"] < 8:
                    plan["fase"] = 9
                    plan["telemetria"]["motivo"] = "bloqueo_lidar"
                if t >= self.horizonte and plan["fase"] < 8:
                    plan["fase"] = 11
                    plan["telemetria"]["motivo"] = "horizonte_agotado"
        fase = int(plan["fase"])
        if fase >= 8:
            orden_v = orden_w = 0.
            plan["modo"] = "fin"
        orden_v, orden_w = self.aplicar_orden(t, plan, orden_v, orden_w)
        fase = int(plan["fase"])

        if isfinite(self.ultimo) and vigente and self.tasa_anterior is not None:
            self.acumulada_sv += .5*(self.tasa_anterior+valor)*(t-self.ultimo)/3600.
        self.tasa_anterior = valor if vigente else None
        self.ultimo = t
        self.modo_anterior = plan["modo"]
        self.publicador.publish(Float64MultiArray(data=[
            t, float(orden_v), float(orden_w), float(fase), float(estado["pixeles"]),
            estado["centro_px"], estado["frente_m"], estado["rango_m"],
        ]))
        meta = plan["meta"]
        fila = {
            **plan["telemetria"],
            "t_s": t, "x_m": pose[0], "y_m": pose[1], "z_m": pose[2], "yaw_rad": pose[3],
            "v_m_s": orden_v, "w_rad_s": orden_w, "v_medida_m_s": v, "w_medida_rad_s": w,
            "modo": plan["modo"], "fase": fase, "v_max_m_s": plan["v_max_m_s"],
            "meta_x_m": None if meta is None else meta[0],
            "meta_y_m": None if meta is None else meta[1],
            "frente_m": estado["frente_m"], "rango_m": estado["rango_m"],
            "pixeles": estado["pixeles"], "edad_lidar_s": estado["edad_lidar_s"],
            "edad_camara_s": estado["edad_camara_s"],
            "inspeccion_confirmada": estado["inspeccion_confirmada"],
            "t_lectura_s": sello, "edad_lectura_s": edad,
            "lectura_valida": int(vigente), "estado_lectura": sensor_estado,
            "indicacion_Sv_h": valor if vigente else None,
            "ultima_indicacion_Sv_h": valor,
            "referencia_instrumento_Sv_h": self.factor*float(
                muestra.media_Gy_s[0] if np.isfinite(muestra.media_Gy_s[0]) else muestra.cota_Gy_s[0]),
            "indicacion_acumulada_parcial_Sv": self.acumulada_sv,
            "origen_dosimetria": origen, "fallo_dosimetro_s": self.fallo_dosimetro_s,
        }
        for nombre, nativa, cota, soporte in zip(self.mapa.nombres, muestra.media_Gy_s,
                                                  muestra.cota_Gy_s, muestra.soporte, strict=True):
            fila[f"tasa_nativa_{nombre}_Gy_s"] = nativa
            fila[f"tasa_mapa_{nombre}_Gy_s"] = cota
            fila[f"soporte_{nombre}"] = soporte
        self.filas.append(fila)
        if fase >= 8:
            self.terminado = True
            self.guardar()
            self.get_logger().info(f"Fase {fase} a t={t:.2f} s.")

    def guardar(self):
        if not self.filas:
            return
        campos = list(dict.fromkeys(k for fila in self.filas for k in fila))
        tmp = Path("registro_ros_m17.csv.tmp")
        with tmp.open("w", newline="", encoding="utf-8") as f:
            salida = csv.DictWriter(f, fieldnames=campos)
            salida.writeheader()
            salida.writerows(self.filas)
        tmp.replace("registro_ros_m17.csv")
        ultimo = self.filas[-1]
        Path("resumen_ros_m17.json").write_text(json.dumps({
            "consignas": len(self.filas), "fase_final": ultimo["fase"], "t_final_s": ultimo["t_s"],
            "motivo": ultimo["motivo"], "fallo_dosimetro_s": self.fallo_dosimetro_s,
            "ultima_lectura_s": ultimo["t_lectura_s"],
        }, indent=2, ensure_ascii=False)+"\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--piloto-dds", action="store_true")
    args = parser.parse_args()
    cfg = json.loads(Path("parametros.json").read_text(encoding="utf-8"))
    dosis = cfg["dosis"]
    campo = Path("/aether") / cfg["campo_openmc"]
    mapa = Dosimetro(campo, k_sigma=dosis["k_sigma"],
                     tasa_sin_soporte_Gy_s=dosis["tasa_sin_soporte_Gy_s"])
    mapa.offsets_m[0] = cfg["instrumento"]["xyz_m"]
    init()
    sensor = Sensor(cfg["instrumento"], mapa)
    control = Control(cfg, mapa, args.piloto_dds)
    executor = SingleThreadedExecutor()
    executor.add_node(sensor)
    executor.add_node(control)
    Path("node_m17_listo.txt").write_text("Nodos M17 listos.\n", encoding="utf-8")
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        control.guardar()
        executor.shutdown()
        sensor.destroy_node()
        control.destroy_node()
        if ok():
            try_shutdown()


if __name__ == "__main__":
    main()
