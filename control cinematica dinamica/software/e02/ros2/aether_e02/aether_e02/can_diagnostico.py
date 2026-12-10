"""Publicación de SocketCAN de banco. El nodo carece de vía de mando."""

from pathlib import Path
from time import monotonic_ns

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .can_banco import BRAZO, ORUGAS, DiagnosticoCan, abrir_socketcan, leer_perfil


class CanDiagnostico(Node):
    def __init__(self):
        super().__init__("aether_can_diagnostico")
        self.interfaz = self.declare_parameter("interfaz", "can0").value
        predeterminada = Path(get_package_share_directory("aether_e02")) / "config" / "can_r07_e02.json"
        config = self.declare_parameter("configuracion", str(predeterminada)).value
        self.perfil = leer_perfil(config)
        self.can = DiagnosticoCan(self.perfil)
        self.canal = None
        self.proxima_conexion = 0
        self.grupos = {
            ORUGAS: self.create_publisher(JointState, "aether/banco/can/orugas_feedback", 1),
            BRAZO: self.create_publisher(JointState, "aether/banco/can/brazo_feedback", 1),
        }
        self.ultima = {}
        self.diagnostico = self.create_publisher(DiagnosticArray, "aether/banco/can/diagnostico", 10)
        reloj = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.020, self.paso, clock=reloj)
        self.create_timer(0.200, self.reportar, clock=reloj)

    def paso(self):
        ahora = monotonic_ns()
        if self.canal is None and ahora >= self.proxima_conexion:
            self.proxima_conexion = ahora + 2_000_000_000
            try:
                self.canal = abrir_socketcan(self.interfaz, self.perfil)
                self.can.error_enlace = None
                self.can.descartadas = 0
            except OSError as exc:
                self.can.error_transporte(str(exc))
        if self.canal is None:
            return
        self.can.leer_pendientes(self.canal)
        if self.can.error_enlace:
            self.canal.close()
            self.canal = None
            return
        ahora = monotonic_ns()
        for nombres, publicador in self.grupos.items():
            estados = [self.can.estado(nombre, ahora) for nombre in nombres]
            if not all(estado == "vigente" for estado, _ in estados):
                continue
            muestras = [muestra for _, muestra in estados]
            firma = tuple(m.medicion_ns for m in muestras)
            if self.ultima.get(nombres) == firma:
                continue
            self.ultima[nombres] = firma
            marca = self.get_clock().now() - Duration(nanoseconds=ahora - min(firma))
            salida = JointState(name=list(nombres), position=[m.posicion_rad for m in muestras],
                                velocity=[m.velocidad_rad_s for m in muestras],
                                effort=[m.par_nm for m in muestras])
            salida.header.stamp = marca.to_msg()
            publicador.publish(salida)

    def resumen(self, nombre, nivel, mensaje, **valores):
        return DiagnosticStatus(
            name="AETHER CAN/" + nombre, hardware_id=self.interfaz, level=nivel,
            message=mensaje,
            values=[KeyValue(key=clave, value=str(valor)) for clave, valor in valores.items()],
        )

    def reportar(self):
        ahora = monotonic_ns()
        salida = DiagnosticArray()
        salida.header.stamp = self.get_clock().now().to_msg()
        mensaje = self.can.error_enlace
        if self.can.bus_off:
            mensaje = "bus-off"
        elif self.can.saturado:
            mensaje = "presupuesto de recepción saturado"
        nivel = DiagnosticStatus.ERROR if mensaje else DiagnosticStatus.OK
        salida.status.append(self.resumen(
            "enlace", nivel, mensaje or "solo recepción",
            perfil_confirmado=self.perfil.confirmado, tramas_invalidas=self.can.invalidas,
            tramas_vencidas=self.can.vencidas, tramas_ajenas=self.can.ajenas,
            descartes_kernel=self.can.descartadas, errores_bus=self.can.errores_bus,
            episodios_bus_off=self.can.bus_off_total, reinicios=self.can.reinicios,
            saturaciones=self.can.saturaciones,
        ))
        for a in self.perfil.actuadores:
            estado, lectura = self.can.estado(a.nombre, ahora)
            nivel = (DiagnosticStatus.ERROR if estado in ("fallo del actuador", "enlace indisponible")
                     else DiagnosticStatus.OK if estado == "vigente" else DiagnosticStatus.STALE)
            salida.status.append(self.resumen(
                a.nombre, nivel, estado, modelo=a.modelo, id_motor=a.id_motor, id_rx=a.id_rx,
                temperatura_c=lectura.temperatura_c if lectura else None,
                codigo_fallo=self.can.fallos.get(a.nombre),
            ))
        self.diagnostico.publish(salida)

    def destroy_node(self):
        if self.canal is not None:
            self.canal.close()
        return super().destroy_node()


def main():
    rclpy.init()
    nodo = None
    try:
        nodo = CanDiagnostico()
        rclpy.spin(nodo)
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
