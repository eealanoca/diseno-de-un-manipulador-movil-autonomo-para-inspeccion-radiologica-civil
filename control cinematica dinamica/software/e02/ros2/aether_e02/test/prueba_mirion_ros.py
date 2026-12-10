"""Prueba de integración local para un entorno ROS 2 Jazzy activo."""

import json
from pathlib import Path
import socket
from tempfile import TemporaryDirectory
from time import monotonic, time_ns
import unittest

try:
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
except ImportError:
    rclpy = None

if rclpy is not None:
    from aether_e02.mirion_ros import MirionRos


@unittest.skipIf(rclpy is None, "requiere el entorno ROS 2 Jazzy")
class TestMirionRos(unittest.TestCase):
    def test_publica_vigencia_y_enclavamiento(self):
        with TemporaryDirectory() as directorio, socket.socket() as servidor:
            servidor.bind(("127.0.0.1", 0))
            servidor.listen()
            servidor.settimeout(2)
            puerto = servidor.getsockname()[1]
            archivo = Path(directorio) / "mirion.json"
            rclpy.init(args=["--ros-args", "-p", f"estado_path:={archivo}",
                             "-p", f"puerto:={puerto}"])
            ejecutor = SingleThreadedExecutor()
            puente = MirionRos()
            observador = rclpy.create_node("aether_prueba_mirion", use_global_arguments=False)
            recibidos = []
            observador.create_subscription(
                DiagnosticArray, "aether/mirion/diagnostico", recibidos.append, 10)
            ejecutor.add_node(puente)
            ejecutor.add_node(observador)

            def esperar(estado):
                plazo = monotonic() + 3.0
                while monotonic() < plazo:
                    ejecutor.spin_once(timeout_sec=0.05)
                    while recibidos:
                        mensaje = recibidos.pop(0)
                        status, = mensaje.status
                        if status.message == estado:
                            self.assertEqual(mensaje.header.frame_id, "dosimetro_link")
                            return status, {campo.key: campo.value for campo in status.values}
                self.fail(f"Diagnóstico no recibido: {estado}")

            def enviar(conexion, secuencia, estado, valor):
                lectura = {
                    "version": 1, "sonda": "STHF-R-EM84483", "origen": "registro",
                    "sesion": "banco01", "secuencia": secuencia, "t_unix_ns": time_ns(),
                    "unidad": "mSv/h", "valor": valor, "estado": estado,
                }
                conexion.sendall(json.dumps(lectura).encode("utf-8") + b"\n")

            try:
                con, _ = servidor.accept()
                with con:
                    esperar("sin_dato")
                    enviar(con, 0, "valida", 2000)
                    valido, datos = esperar("valida")
                    self.assertEqual(valido.level, DiagnosticStatus.OK)
                    self.assertEqual(datos["tasa_sv_h"], "2.0")
                    self.assertEqual(datos["tramo_sin_fallos"], "true")
                    enviar(con, 1, "saturada", None)
                    saturado, datos = esperar("saturada")
                    self.assertEqual(saturado.level, DiagnosticStatus.ERROR)
                    self.assertEqual(datos["lectura_vigente"], "false")
                    enviar(con, 2, "valida", 2000)
                    recuperado, datos = esperar("valida")
                    self.assertEqual(recuperado.level, DiagnosticStatus.ERROR)
                    self.assertEqual(datos["lectura_vigente"], "true")
                    self.assertEqual(datos["tramo_sin_fallos"], "false")
            finally:
                ejecutor.shutdown()
                observador.destroy_node()
                puente.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
