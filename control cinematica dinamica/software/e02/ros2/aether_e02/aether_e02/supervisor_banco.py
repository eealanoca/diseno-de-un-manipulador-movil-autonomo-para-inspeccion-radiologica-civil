"""Diagnóstico pasivo de sensores y enclavamientos para puesta en marcha."""

from functools import partial
import math
from time import monotonic

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import Bool

from .frescura import Frescura
from .navegacion import profundidad_central


class SupervisorBanco(Node):
    def __init__(self):
        super().__init__("aether_supervisor_banco")
        sensor_data = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        enlaces = {
            "lidar": (LaserScan, "scan", self.lidar, 0.40),
            "profundidad": (Image, "camera/stereo/depth", profundidad_central, 0.50),
            "imu": (Imu, "camera/imu", self.imu, 0.30),
            "enlace_io": (Bool, "aether/enlace_io", lambda msg: msg.data, 0.20),
            "cadena_io": (Bool, "aether/cadena_io", lambda msg: msg.data, 0.20),
            "estiba_io": (Bool, "aether/estiba_io", lambda msg: msg.data, 0.20),
            "pestillo": (Bool, "aether/pestillo", lambda msg: msg.data, 0.20),
            "permiso_orugas": (Bool, "aether/permiso_orugas", lambda msg: msg.data, 0.20),
            "permiso_brazo": (Bool, "aether/permiso_brazo", lambda msg: msg.data, 0.20),
        }
        self.medidas = {}
        for nombre, (clase, canal, validar, plazo) in enlaces.items():
            self.medidas[nombre] = Frescura(plazo)
            qos = 1 if clase is Bool else sensor_data
            self.create_subscription(clase, canal, partial(self.recibir, nombre, validar), qos)
        canales_diagnostico = {
            "can": "aether/banco/can/diagnostico",
            "mirion": "aether/mirion/diagnostico",
        }
        self.diagnosticos = {}
        for nombre, canal in canales_diagnostico.items():
            if self.declare_parameter(nombre + "_diagnostico", False).value:
                self.diagnosticos[nombre] = Frescura(1.0)
                self.create_subscription(
                    DiagnosticArray, canal, partial(self.recibir_diagnostico, nombre), 1
                )
        self.publicar = self.create_publisher(DiagnosticArray, "aether/diagnostico_banco", 10)
        self.create_timer(0.20, self.evaluar)

    @staticmethod
    def lidar(msg):
        if not math.isfinite(msg.range_min) or not math.isfinite(msg.range_max):
            return None
        validos = [x for x in msg.ranges if x == math.inf or msg.range_min <= x <= msg.range_max]
        return len(validos) if 0 <= msg.range_min < msg.range_max and len(validos) >= 5 else None

    @staticmethod
    def imu(msg):
        eje = msg.angular_velocity
        return eje.z if all(math.isfinite(x) for x in (eje.x, eje.y, eje.z)) else None

    def recibir(self, nombre, validar, mensaje):
        self.medidas[nombre].registrar(validar(mensaje), monotonic())

    def recibir_diagnostico(self, nombre, mensaje):
        self.diagnosticos[nombre].registrar(tuple(mensaje.status) or None, monotonic())

    @staticmethod
    def diagnostico(nombre, nivel, texto, valores=()):
        return DiagnosticStatus(
            name="AETHER banco/" + nombre,
            hardware_id="AETHER-E02-M18",
            level=nivel,
            message=texto,
            values=[KeyValue(key=clave, value=str(valor)) for clave, valor in valores],
        )

    def evaluar(self):
        salida = DiagnosticArray()
        salida.header.stamp = self.get_clock().now().to_msg()
        ahora = monotonic()
        for nombre, muestra in self.medidas.items():
            estado, edad = muestra.estado(ahora)
            nivel = DiagnosticStatus.OK if estado == "vigente" else DiagnosticStatus.WARN
            if estado == "vigente" and nombre == "enlace_io" and not muestra.valor:
                nivel, estado = DiagnosticStatus.WARN, "sin telemetría USB válida"
            if estado == "vigente" and nombre.startswith("permiso_") and muestra.valor:
                nivel, estado = DiagnosticStatus.ERROR, "permiso inesperado en banco"
            valores = [("edad_recepcion_s", format(edad, ".3f"))] if edad is not None else []
            if estado in ("vigente", "permiso inesperado en banco"):
                valores.append(("valor", muestra.valor))
            salida.status.append(self.diagnostico(nombre, nivel, estado, valores))
        salida.status.append(self.diagnostico(
            "accionamiento", DiagnosticStatus.WARN,
            "Modo de observación. El arranque carece de nodo actuador."
        ))
        for interfaz in ("can", "mirion"):
            muestra = self.diagnosticos.get(interfaz)
            if muestra is None:
                salida.status.append(self.diagnostico(interfaz, DiagnosticStatus.WARN,
                                                      "Diagnóstico opcional desactivado"))
                continue
            estado, _ = muestra.estado(ahora)
            if estado == "vigente":
                salida.status.extend(muestra.valor)
            else:
                salida.status.append(self.diagnostico(interfaz, DiagnosticStatus.STALE, estado))
        self.publicar.publish(salida)


def main():
    rclpy.init()
    nodo = None
    try:
        nodo = SupervisorBanco()
        rclpy.spin(nodo)
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
