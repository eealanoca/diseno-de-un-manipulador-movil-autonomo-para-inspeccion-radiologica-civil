"""Dosímetro y supervisor de AETHER M16 conectados a Gazebo por ROS 2."""

import argparse
import csv
import json
import math
from pathlib import Path
from time import monotonic

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy import init, ok, try_shutdown
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float64MultiArray

from navegacion import Navegacion, percepcion, segundos

PLANTA = "/aether/m13/"
DOSIMETRO = "/aether/m16/dosimetro"
ACEPTACION_POSE_RAD = 0.05


def pose_gazebo(odom):
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    return p.x, p.y, p.z, yaw


class SensorDosis(Node):
    """Muestrea el campo a la pose física y transmite la observación fechada."""

    def __init__(self, modelo):
        super().__init__("dosimetro_virtual_m16")
        self.modelo = modelo
        self.ultimo_t = -1.0
        self.pub = self.create_publisher(DiagnosticArray, DOSIMETRO, 10)
        self.create_subscription(Odometry, PLANTA + "odom", self.leer, 10)

    def leer(self, odom):
        t = segundos(odom.header.stamp)
        if t <= self.ultimo_t:
            return
        self.ultimo_t = t
        muestra = DiagnosticArray()
        muestra.header.stamp = odom.header.stamp
        muestra.header.frame_id = "dosimetro_link"
        if self.modelo is None:
            muestra.status = [DiagnosticStatus(
                level=DiagnosticStatus.WARN, name="piloto_dds",
                hardware_id="dosimetro_virtual_openmc", message="Prueba de intercambio ROS 2",
            )]
        else:
            lectura = self.modelo.medir(pose_gazebo(odom))
            for nombre, media, sigma, cota, soporte in zip(
                self.modelo.nombres, lectura.media_Gy_s, lectura.sigma_Gy_s,
                lectura.cota_Gy_s, lectura.soporte,
                strict=True,
            ):
                muestra.status.append(DiagnosticStatus(
                    level=DiagnosticStatus.OK if soporte == 3 else DiagnosticStatus.WARN,
                    name=nombre, hardware_id="dosimetro_virtual_openmc",
                    message="Campo OpenMC M12 en Gy(Si)/s",
                    values=[
                        KeyValue(key="media_Gy_s", value=str(float(media))),
                        KeyValue(key="sigma_Gy_s", value=str(float(sigma))),
                        KeyValue(key="cota_Gy_s", value=str(float(cota))),
                        KeyValue(key="soporte", value=str(int(soporte))),
                    ],
                ))
        self.pub.publish(muestra)


class Control(Node):
    def __init__(self, cfg, supervisor, modelo, piloto):
        super().__init__("supervisor_radiologico_m16")
        self.supervisor = supervisor
        self.modelo = modelo
        self.piloto = piloto
        self.periodo = cfg["periodo_control_s"]
        self.horizonte = cfg.get("horizonte_s", 200)
        self.base_xy = tuple(cfg["puntos"][0][:2])
        self.navegacion = Navegacion(self.periodo)
        self.filas = []
        self.odom = self.scan = self.rgb = self.lectura = None
        self.ultimo_t = -1.0
        self.espera_hasta = 0.0
        self.instante_inspeccion = None
        self.ultima_fase = None
        self.terminado = False
        self.cuenta_dosis_ros = 0
        self.pub = self.create_publisher(Float64MultiArray, PLANTA + "consigna_simulink", 10)
        self.create_subscription(Odometry, PLANTA + "odom", self.recibir_odom, 10)
        self.create_subscription(LaserScan, PLANTA + "scan", self.recibir_scan, 10)
        self.create_subscription(Image, PLANTA + "camera/image_raw", self.recibir_imagen, 10)
        self.create_subscription(DiagnosticArray, DOSIMETRO, self.recibir_dosis, 10)
        self.create_timer(.01, self.decidir)

    def recibir_odom(self, msg):
        nuevo = segundos(msg.header.stamp)
        if self.odom is None or nuevo > segundos(self.odom.header.stamp):
            self.odom = msg
            self.espera_hasta = monotonic() + .16

    def recibir_scan(self, msg):
        self.scan = msg

    def recibir_imagen(self, msg):
        self.rgb = msg

    def recibir_dosis(self, msg):
        if msg.header.frame_id == "dosimetro_link":
            self.lectura = msg
            self.cuenta_dosis_ros += 1

    def actualiza_inspeccion(self, t, velocidad, giro, estado):
        confirmacion = (
            self.ultima_fase == "inspeccion" and estado["marcador_confirmado"]
            and abs(estado["rumbo_rad"]) < ACEPTACION_POSE_RAD
            and abs(velocidad) <= .018 and abs(giro) <= .04
        )
        if confirmacion:
            if self.instante_inspeccion is None:
                self.instante_inspeccion = t
        else:
            self.instante_inspeccion = None
        return self.instante_inspeccion is not None and t - self.instante_inspeccion >= 2.0 - 1e-8

    def dosimetria(self, t):
        coincide = self.lectura is not None and abs(segundos(self.lectura.header.stamp) - t) <= 1e-8
        if not coincide or self.modelo is None:
            return {"dosis_vigente": bool(coincide), "tasas_Gy_s": None, "media_Gy_s": None, "soporte": None}
        if tuple(status.name for status in self.lectura.status) != tuple(self.modelo.nombres):
            return {"dosis_vigente": False, "tasas_Gy_s": None, "media_Gy_s": None, "soporte": None}
        datos = [{par.key: par.value for par in status.values} for status in self.lectura.status]
        return {
            "dosis_vigente": True,
            "tasas_Gy_s": [float(d["cota_Gy_s"]) for d in datos],
            "media_Gy_s": [float(d["media_Gy_s"]) for d in datos],
            "soporte": [int(d["soporte"]) for d in datos],
        }

    def decidir(self):
        if self.terminado or self.odom is None:
            return
        t = segundos(self.odom.header.stamp)
        if t <= self.ultimo_t:
            return
        estado = percepcion(self.scan, self.rgb, t)
        dosimetria = self.dosimetria(t)
        if not (estado["lidar_vigente"] and estado["camara_vigente"] and dosimetria["dosis_vigente"]):
            if monotonic() < self.espera_hasta:
                return
        self.ultimo_t = t
        pose = pose_gazebo(self.odom)
        v_medida = self.odom.twist.twist.linear.x
        w_medida = self.odom.twist.twist.angular.z
        estado.update(dosimetria)
        estado["inspeccion_confirmada"] = self.actualiza_inspeccion(t, v_medida, w_medida, estado)
        if self.piloto:
            fase = 8 if t >= 3 else 1
            plan = {"modo": "piloto_dds", "fase": fase, "v_max_m_s": 0., "telemetria": {}}
            v, w = 0., 0.
        else:
            plan = self.supervisor.actualizar(t, pose, v_medida, w_medida, estado)
            meta_retorno = plan.get("meta")
            if plan["modo"] == "retorno" and meta_retorno is not None:
                plan["acoplar_base"] = tuple(meta_retorno[:2]) == self.base_xy
            v, w, bloqueado = self.navegacion.consigna(plan, pose, estado)
            fase = int(plan["fase"])
            if bloqueado and fase < 8:
                fase = 9
                plan["telemetria"]["motivo"] = "bloqueo_lidar"
            if t >= self.horizonte and fase < 8:
                fase = 11
                plan["telemetria"]["motivo"] = "horizonte_agotado"
            if fase >= 8:
                v, w = 0., 0.
                plan["modo"] = "fin"
        self.ultima_fase = plan["modo"]
        self.pub.publish(Float64MultiArray(data=[
            t, float(v), float(w), float(fase), float(estado["pixeles"]),
            estado["centro_px"], estado["frente_m"], estado["rango_m"],
        ]))
        meta = plan.get("meta")
        if meta is None:
            meta = (None, None)
        fila = {
            **plan["telemetria"],
            "t_s": t, "x_m": pose[0], "y_m": pose[1], "z_m": pose[2], "yaw_rad": pose[3],
            "v_m_s": v, "w_rad_s": w, "v_medida_m_s": v_medida, "w_medida_rad_s": w_medida,
            "modo": plan["modo"], "fase": fase, "v_max_m_s": plan["v_max_m_s"],
            "meta_x_m": meta[0],
            "meta_y_m": meta[1],
            "frente_m": estado["frente_m"], "rango_m": estado["rango_m"],
            "pixeles": estado["pixeles"], "respaldo_lidar": estado["respaldo"],
            "edad_lidar_s": estado["edad_lidar_s"], "edad_camara_s": estado["edad_camara_s"],
            "dosis_vigente": estado["dosis_vigente"],
            "t_dosimetro_s": t if estado["dosis_vigente"] else None,
            "inspeccion_confirmada": estado["inspeccion_confirmada"],
        }
        if self.modelo is not None and estado["tasas_Gy_s"] is not None:
            for nombre, media, cota, valido in zip(
                self.modelo.nombres, estado["media_Gy_s"], estado["tasas_Gy_s"],
                estado["soporte"], strict=True,
            ):
                fila[f"tasa_nativa_{nombre}_Gy_s"] = media
                fila[f"tasa_cota_{nombre}_Gy_s"] = cota
                fila[f"soporte_{nombre}"] = valido
        self.filas.append(fila)
        if fase >= 8:
            self.terminado = True
            self.guardar()
            self.get_logger().info(f"Fase {fase} a t={t:.2f} s, {self.cuenta_dosis_ros} mensajes de dosímetro")

    def guardar(self):
        if not self.filas:
            return
        campos = list(dict.fromkeys(k for fila in self.filas for k in fila))
        tmp = Path("registro_ros_m16.csv.tmp")
        with tmp.open("w", newline="", encoding="utf-8") as f:
            registro = csv.DictWriter(f, fieldnames=campos)
            registro.writeheader()
            registro.writerows(self.filas)
        tmp.replace("registro_ros_m16.csv")
        Path("resumen_ros_m16.json").write_text(
            json.dumps({
                "mensajes_dosimetro": self.cuenta_dosis_ros,
                "consignas": len(self.filas), "fase_final": self.filas[-1]["fase"],
                "periodo_control_s": self.periodo, "piloto": self.piloto,
                "t_final_s": self.filas[-1]["t_s"],
            }, indent=2) + "\n", encoding="utf-8",
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--piloto-dds", action="store_true")
    args = parser.parse_args()
    cfg = json.loads(Path("parametros.json").read_text(encoding="utf-8"))
    modelo = supervisor = None
    if not args.piloto_dds:
        from dosimetro import Dosimetro
        from supervisor import Supervisor

        dosis = cfg["dosis"]
        campo = Path("/aether") / cfg["campo_openmc"]
        modelo = Dosimetro(
            campo, k_sigma=dosis["k_sigma"],
            tasa_sin_soporte_Gy_s=dosis["tasa_sin_soporte_Gy_s"],
        )
        supervisor = Supervisor(cfg, modelo)
    init()
    sensor, control = SensorDosis(modelo), Control(cfg, supervisor, modelo, args.piloto_dds)
    executor = SingleThreadedExecutor()
    executor.add_node(sensor)
    executor.add_node(control)
    Path("node_m16_listo.txt").write_text("Nodos dosimétrico y supervisor listos.\n", encoding="utf-8")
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
