"""Prueba ROS 2 con un puerto seudoterminal. No accede a dispositivos."""

import math
import os
from pathlib import Path
import pty
import struct
import sys
from time import monotonic

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import UInt8

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2" / "aether_e02"))
from aether_e02.frescura import Frescura
from aether_e02.puente_io import PuenteIO, estado_de_linea
from aether_e02.supervisor_banco import SupervisorBanco


def esperar(ejecutor, condicion, publicar=lambda: None):
    fin = monotonic() + 5
    while monotonic() < fin:
        publicar()
        ejecutor.spin_once(timeout_sec=0.02)
        if condicion():
            return
    raise AssertionError("No llegó el diagnóstico esperado dentro de 5 s.")


def verificar():
    muestra = Frescura(0.5)
    assert muestra.estado(10)[0] == "sin dato"
    muestra.registrar(False, 10)
    assert muestra.estado(10.5)[0] == "vigente"
    assert muestra.estado(10.51)[0] == "caducado"
    muestra.registrar(None, 11)
    assert muestra.estado(11)[0] == "inválido"
    assert estado_de_linea(b"E02,0,1,1,0,0") == (False, True, True, False, False)
    assert estado_de_linea(b"E02,0,\xff1,1,0,0") is None

    os.environ.setdefault("ROS_DOMAIN_ID", "92")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    rclpy.init(args=["--ros-args", "-p", "serial_device:=" + os.ttyname(slave),
                     "-p", "solo_seguro:=true"])
    ejecutor = SingleThreadedExecutor()
    supervisor = SupervisorBanco()
    puente = PuenteIO()
    prueba = rclpy.create_node("aether_prueba_banco")
    nodos = (supervisor, puente, prueba)
    try:
        for nodo in nodos:
            ejecutor.add_node(nodo)
        vistos = {}
        def recibir(message):
            vistos.clear()
            vistos.update({s.name.split("/", 1)[1]: s for s in message.status})
        prueba.create_subscription(DiagnosticArray, "aether/diagnostico_banco", recibir, 10)
        scan = prueba.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        depth = prueba.create_publisher(Image, "camera/stereo/depth", qos_profile_sensor_data)
        imu = prueba.create_publisher(Imu, "camera/imu", qos_profile_sensor_data)
        orden = prueba.create_publisher(UInt8, "aether/orden_modo", 10)
        espera = ("lidar", "profundidad", "imu", "enlace_io")
        esperar(ejecutor, lambda: all(k in vistos and vistos[k].message == "sin dato"
                                       for k in espera[:3]))

        emitido = bytearray()
        siguiente = 0
        def inyectar():
            nonlocal siguiente
            ahora = monotonic()
            if ahora < siguiente:
                return
            siguiente = ahora + 0.02
            scan.publish(LaserScan(range_min=0.05, range_max=10.0, ranges=[2.0]*5))
            depth.publish(Image(encoding="16UC1", width=20, height=20, step=40,
                                data=struct.pack("<H", 2000)*400))
            imu.publish(Imu())
            orden.publish(UInt8(data=3))
            os.write(master, b"E02,1,1,1,0,0\n")
            try:
                emitido.extend(os.read(master, 4096))
            except BlockingIOError:
                pass
        esperar(ejecutor, lambda: all(k in vistos and vistos[k].level == DiagnosticStatus.OK
                                       for k in espera), inyectar)
        assert b"S" in emitido and set(emitido) <= {ord("S"), ord("\n"), ord("\r")}
        assert prueba.count_subscribers("aether/orden_modo") == 0
        assert prueba.count_publishers("aether/cmd_vel_guarded") == 0
        esperar(ejecutor, lambda: vistos.get("enlace_io") is not None and
                vistos["enlace_io"].message == "sin telemetría USB válida" and
                all(vistos[k].message == "caducado" for k in espera[:3]))
        assert supervisor.lidar(LaserScan(range_min=math.nan, range_max=10.0)) is None
        print("ROS 2/PTY: arranque sin datos, sensores vigentes, orden S, caducidad y pérdida USB.")
    finally:
        for nodo in reversed(nodos):
            nodo.destroy_node()
        ejecutor.shutdown()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)


if __name__ == "__main__":
    verificar()
