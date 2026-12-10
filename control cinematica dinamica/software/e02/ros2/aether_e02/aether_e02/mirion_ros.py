"""Nodo pasivo ROS 2 para la pasarela gamma de AETHER."""

from collections import deque
from ipaddress import ip_address
from pathlib import Path
from threading import Event, Lock, Thread
from time import monotonic, time_ns

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.node import Node

from .mirion_pasarela import MonitorGamma, recibir_tcp


class MirionRos(Node):
    def __init__(self):
        super().__init__("aether_mirion")
        valores = {
            "host": "127.0.0.1", "puerto": 8765, "id_sonda": "STHF-R-EM84483",
            "origen": "registro", "caducidad_s": 1.5, "tolerancia_reloj_s": 0.10,
            "estado_path": str(Path.home() / ".local/state/aether/mirion.json"),
        }
        for nombre, valor in valores.items():
            self.declare_parameter(nombre, valor)
        parametros = {nombre: self.get_parameter(nombre).value for nombre in valores}
        host, puerto = parametros["host"], parametros["puerto"]
        if not ip_address(host).is_loopback or not 1 <= puerto <= 65535:
            raise ValueError("la pasarela debe usar un puerto válido en la interfaz local")
        if not parametros["estado_path"]:
            raise ValueError("falta el archivo de estado persistente")
        self.monitor = MonitorGamma(
            parametros["id_sonda"], parametros["origen"], parametros["estado_path"],
            parametros["caducidad_s"], parametros["tolerancia_reloj_s"],
        )
        self.detener = Event()
        self.cerrojo = Lock()
        self.eventos = deque(maxlen=64)
        self.desbordamiento = False
        self.error_persistencia = False
        self.publicar = self.create_publisher(DiagnosticArray, "aether/mirion/diagnostico", 10)
        self.create_timer(0.10, self.evaluar)
        self.hilo = Thread(
            target=recibir_tcp, args=(host, puerto, self.detener, self.encolar), daemon=True,
        )
        self.hilo.start()

    def encolar(self, evento, recibido_ns, recibido_mono):
        with self.cerrojo:
            if len(self.eventos) == self.eventos.maxlen:
                self.eventos.clear()
                self.desbordamiento = True
            self.eventos.append((evento, recibido_ns, recibido_mono))

    def evaluar(self):
        if not self.error_persistencia:
            with self.cerrojo:
                eventos = list(self.eventos)
                self.eventos.clear()
                desbordada, self.desbordamiento = self.desbordamiento, False
            try:
                if desbordada:
                    self.monitor.error_enlace("cola_desbordada")
                for evento, recibido_ns, recibido_mono in eventos:
                    if isinstance(evento, str):
                        self.monitor.error_enlace(evento)
                    else:
                        self.monitor.recibir(evento, recibido_ns, recibido_mono)
                datos = self.monitor.diagnostico(time_ns(), monotonic())
            except OSError as error:
                self.get_logger().error(f"Fallo al persistir el estado gamma: {error}")
                self.error_persistencia = True
                self.detener.set()
        if self.error_persistencia:
            datos = {"estado": "error_persistencia", "origen": self.monitor.origen,
                     "lectura_vigente": False, "tramo_sin_fallos": False}

        nivel = DiagnosticStatus.OK if datos["tramo_sin_fallos"] else DiagnosticStatus.WARN
        if datos.get("enclavamiento") or self.error_persistencia:
            nivel = DiagnosticStatus.ERROR
        salida = DiagnosticArray()
        salida.header.stamp = self.get_clock().now().to_msg()
        salida.header.frame_id = "dosimetro_link"
        salida.status = [DiagnosticStatus(
            level=nivel, name="AETHER Mirion", message=datos["estado"],
            hardware_id=self.monitor.sonda,
            values=[KeyValue(key=clave, value=str(valor).lower() if type(valor) is bool else str(valor))
                    for clave, valor in datos.items() if valor is not None],
        )]
        self.publicar.publish(salida)

    def destroy_node(self):
        self.detener.set()
        self.hilo.join(timeout=1.0)
        self.monitor.cerrar()
        super().destroy_node()


def main():
    rclpy.init()
    nodo = None
    try:
        nodo = MirionRos()
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
