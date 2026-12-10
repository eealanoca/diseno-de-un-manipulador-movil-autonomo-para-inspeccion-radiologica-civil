"""Comprueba ocho nodos MIT y los fallos del receptor SocketCAN en un banco local."""

import argparse
import json
from pathlib import Path
import socket
import subprocess
import sys
from time import monotonic, monotonic_ns, sleep, time_ns
import unittest


PAQUETE = Path(__file__).resolve().parents[1] / "ros2" / "aether_e02"
sys.path.insert(0, str(PAQUETE))
from aether_e02.can_banco import (
    CAN_ERR_BUSOFF, CAN_ERR_FLAG, CAN_ERR_RESTARTED, CAN_RTR_FLAG,
    TRAMA, DiagnosticoCan, MuestraCan, abrir_socketcan, configurar_recepcion,
    leer_perfil, transmitir_banco, trama_mit_banco,
)


PERFIL = leer_perfil(PAQUETE / "config" / "can_r07_e02.json")
ORDEN_CERO = (0.0, 0.0, 0.0, 0.0, 0.0)


def retorno(motor, error=0, dlc=8):
    # P=0x8000, V=0x800, T=0x800 y 65-40=25 °C.
    datos = bytes([motor.id_motor, 0x80, 0, 0x80, 0x08, 0, 65, error])
    return TRAMA.pack(motor.id_rx, dlc, datos)


class PruebaCan(unittest.TestCase):
    def setUp(self):
        self.receptor, self.emulador = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.addCleanup(self.receptor.close)
        self.addCleanup(self.emulador.close)
        configurar_recepcion(self.receptor)
        self.emulador.setblocking(False)
        self.diag = DiagnosticoCan(PERFIL)
        self.j2 = PERFIL.actuadores[3]

    def espera(self, nombre):
        return self.diag.estado(nombre, monotonic_ns())

    def recibir(self, trama):
        self.emulador.send(trama)
        self.diag.leer_pendientes(self.receptor)

    def enviar(self, actuador, orden=ORDEN_CERO, desde=None, permiso=True):
        instante = monotonic_ns() if desde is None else desde
        return transmitir_banco(self.receptor, self.diag, actuador, orden, instante, permiso)

    def test_ocho_canales_rx_y_tx(self):
        for actuador in PERFIL.actuadores:
            self.emulador.send(retorno(actuador))
        self.diag.leer_pendientes(self.receptor)
        for actuador in PERFIL.actuadores:
            estado, medida = self.espera(actuador.nombre)
            self.assertEqual(estado, "vigente")
            self.assertEqual(medida.temperatura_c, 25)
            self.assertAlmostEqual(medida.posicion_rad, 12.5 / 65535)
            self.assertAlmostEqual(medida.velocidad_rad_s, actuador.escala.velocidad[1] / 4095)
            self.assertAlmostEqual(medida.par_nm, actuador.escala.par[1] / 4095)
            self.assertTrue(self.enviar(actuador))
            self.assertEqual(TRAMA.unpack(self.emulador.recv(TRAMA.size)),
                             (actuador.id_motor, 8, bytes.fromhex("8000800000000800")))
        self.assertEqual(PERFIL.actuadores[4].modelo, "AK80-64")
        self.assertTrue(self.enviar(self.j2, (0, 0.25, 20, 0.25, 1.0)))
        self.assertEqual(TRAMA.unpack(self.emulador.recv(TRAMA.size))[2],
                         bytes.fromhex("800083f0a40cd80e"))

    def test_limites_permiso_y_caducidad(self):
        instante = monotonic_ns()
        with self.assertRaises(PermissionError):
            self.enviar(self.j2)
        self.recibir(retorno(self.j2))
        for valores in ((0, 0.49, 0, 0, 0), (3, 0, 0, 0, 0), (0, 0, 0, 0, 48.5)):
            with self.assertRaises(ValueError):
                self.enviar(self.j2, valores)
        with self.assertRaises(ValueError):
            trama_mit_banco(PERFIL.actuadores[0], 0, 0, 1, 0, 0)
        with self.assertRaises(PermissionError):
            self.enviar(self.j2, permiso=False)
        with self.assertRaises(PermissionError):
            self.enviar(self.j2, desde=instante - PERFIL.edad_max_ns)
        self.assertEqual(self.diag.estado("j2", monotonic_ns() + PERFIL.edad_max_ns)[0], "caducado")
        with self.assertRaises(BlockingIOError):
            self.emulador.recv(TRAMA.size)

    def test_frames_invalidos_y_fallo_de_motor(self):
        self.recibir(retorno(self.j2, dlc=7))
        self.recibir(b"corta")
        self.recibir(TRAMA.pack(self.j2.id_rx | CAN_RTR_FLAG, 8, bytes(8)))
        self.recibir(TRAMA.pack(self.j2.id_rx, 8, bytes(8)))
        self.assertEqual(self.diag.invalidas, 4)
        self.assertEqual(self.espera("j2")[0], "sin dato")
        self.recibir(retorno(self.j2, error=3))
        self.assertEqual(self.diag.fallos["j2"], 3)
        self.assertEqual(self.espera("j2")[0], "fallo del actuador")
        with self.assertRaises(PermissionError):
            self.enviar(self.j2)
        self.recibir(retorno(self.j2))
        self.assertEqual(self.espera("j2")[0], "vigente")

    def test_bus_off_y_reinicio(self):
        self.recibir(retorno(self.j2))
        self.recibir(TRAMA.pack(CAN_ERR_FLAG | CAN_ERR_BUSOFF, 8, bytes(8)))
        self.recibir(retorno(self.j2))
        self.assertEqual(self.espera("j2")[0], "enlace indisponible")
        self.assertEqual(self.diag.bus_off_total, 1)
        with self.assertRaises(PermissionError):
            self.enviar(self.j2)
        self.recibir(TRAMA.pack(CAN_ERR_FLAG | CAN_ERR_RESTARTED, 8, bytes(8)))
        self.assertEqual(self.diag.reinicios, 1)
        self.assertEqual(self.espera("j2")[0], "sin dato")
        self.recibir(retorno(self.j2))
        self.assertEqual(self.espera("j2")[0], "vigente")

    def test_backpressure_y_edad_de_cola(self):
        self.recibir(retorno(self.j2))
        self.receptor.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
        for _ in range(64):
            if not self.enviar(self.j2):
                break
        else:
            self.fail("El receptor emulado no produjo backpressure.")
        self.assertIn(self.diag.error_enlace, ("EAGAIN", "ENOBUFS"))
        self.assertEqual(self.espera("j2")[0], "enlace indisponible")
        with self.assertRaises(PermissionError):
            self.enviar(self.j2)
        ahora = time_ns()
        trama = MuestraCan(self.j2.id_rx, retorno(self.j2)[-8:], ahora - PERFIL.edad_max_ns - 1)
        self.diag.aceptar(trama, monotonic_ns(), ahora)
        self.assertEqual(self.diag.vencidas, 1)
        self.emulador.send(retorno(self.j2))
        self.diag.leer_pendientes(self.receptor, presupuesto=1)
        self.assertEqual(self.espera("j2")[0], "enlace indisponible")
        self.recibir(retorno(self.j2))
        self.assertEqual(self.espera("j2")[0], "vigente")


def verificar_vcan(interfaz):
    arg = ["ip", "-details", "-json", "link", "show", "dev", interfaz]
    (estado,) = json.loads(subprocess.check_output(arg, text=True))
    if estado.get("linkinfo", {}).get("info_kind") != "vcan":
        raise ValueError("La inyección solo admite un enlace Linux vcan.")
    with abrir_socketcan(interfaz, PERFIL) as receptor, socket.socket(
        socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW
    ) as emulador:
        emulador.bind((interfaz,))
        diag = DiagnosticoCan(PERFIL)
        for actuador in PERFIL.actuadores:
            emulador.send(retorno(actuador))
        limite = monotonic() + 0.08
        while monotonic() < limite:
            diag.leer_pendientes(receptor)
            instante = monotonic_ns()
            if all(diag.estado(a.nombre, instante)[0] == "vigente" for a in PERFIL.actuadores):
                print("SocketCAN/vcan: ocho realimentaciones en el socket CAN_RAW.")
                return
            sleep(0.001)
    raise RuntimeError("No llegaron las ocho realimentaciones por vcan.")


def verificar_ros(interfaz):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import JointState

    from aether_e02.can_banco import BRAZO, ORUGAS
    from aether_e02.can_diagnostico import CanDiagnostico

    rclpy.init(args=["--ros-args", "-p", f"interfaz:={interfaz}"])
    ejecutor = SingleThreadedExecutor()
    puente = CanDiagnostico()
    prueba = rclpy.create_node("verificar_can")
    grupos = {}
    diagnosticos = {}

    def recibir_estado(mensaje):
        grupos[tuple(mensaje.name)] = mensaje.position

    def recibir_diagnostico(mensaje):
        diagnosticos.update((v.name, v.message) for v in mensaje.status)

    try:
        ejecutor.add_node(puente)
        ejecutor.add_node(prueba)
        for grupo in ("orugas", "brazo"):
            prueba.create_subscription(JointState, f"aether/banco/can/{grupo}_feedback", recibir_estado, 1)
        prueba.create_subscription(DiagnosticArray, "aether/banco/can/diagnostico", recibir_diagnostico, 10)
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as emulador:
            emulador.bind((interfaz,))
            limite = monotonic() + 5
            siguiente = 0
            while monotonic() < limite:
                if monotonic() >= siguiente:
                    for actuador in PERFIL.actuadores:
                        emulador.send(retorno(actuador))
                    siguiente = monotonic() + 0.04
                ejecutor.spin_once(timeout_sec=0.01)
                if set(grupos) == {ORUGAS, BRAZO} and diagnosticos.get("AETHER CAN/j6") == "vigente":
                    break
            else:
                raise RuntimeError("Faltan tramas de realimentación o diagnóstico ROS 2.")
        limite = monotonic() + 2
        while monotonic() < limite:
            ejecutor.spin_once(timeout_sec=0.01)
            if diagnosticos.get("AETHER CAN/j6") == "caducado":
                print("vcan–ROS 2: grupos de 2 y 6 ejes y caducidad publicada.")
                return
        raise RuntimeError("Falta el diagnóstico ROS 2 de caducidad.")
    finally:
        ejecutor.shutdown()
        prueba.destroy_node()
        puente.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--vcan", help="Interfaz vcan existente para la comprobación adicional.")
    p.add_argument("--ros", action="store_true", help="Amplía la comprobación vcan a ROS 2 Jazzy instalado.")
    args = p.parse_args()
    if args.ros and not args.vcan:
        p.error("--ros requiere --vcan.")
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(PruebaCan)
    if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
        sys.exit(1)
    if args.vcan:
        verificar_vcan(args.vcan)
    if args.ros:
        verificar_ros(args.vcan)
