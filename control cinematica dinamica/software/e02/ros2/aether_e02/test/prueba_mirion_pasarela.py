import json
from pathlib import Path
from queue import Queue
import socket
from tempfile import TemporaryDirectory
from threading import Event, Thread
from time import time_ns
import unittest

from aether_e02.mirion_pasarela import Lectura, MonitorGamma, recibir_tcp


SONDA = "STHF-R-EM84483"
T0 = 1_700_000_000_000_000_000


def trama(**cambios):
    datos = {
        "version": 1, "sonda": SONDA, "origen": "registro", "sesion": "banco01",
        "secuencia": 0, "t_unix_ns": T0,
        "unidad": "mSv/h", "valor": 2000, "estado": "valida",
    }
    datos.update(cambios)
    return json.dumps(datos).encode("utf-8")


class TestMonitor(unittest.TestCase):
    def setUp(self):
        directorio = TemporaryDirectory()
        self.addCleanup(directorio.cleanup)
        self.archivo = Path(directorio.name) / "estado.json"

    def nuevo_monitor(self, origen="registro"):
        monitor = MonitorGamma(SONDA, origen, self.archivo)
        self.addCleanup(monitor.cerrar)
        return monitor

    def test_rango_unidad_y_trama(self):
        self.assertEqual(Lectura.desde_trama(trama()).tasa_sv_h, 2.0)
        self.assertEqual(Lectura.desde_trama(trama(unidad="uSv/h", valor=1000)).tasa_sv_h, 0.001)
        self.assertEqual(Lectura.desde_trama(trama(valor=1_000_000)).estado, "saturada")
        self.assertEqual(Lectura.desde_trama(trama(valor=0.5)).estado, "fuera_de_rango")
        for datos in (
            trama(unidad="Gy/h"), trama(valor=bool(True)), trama(valor=float("nan")),
            trama(version=True), trama(estado="saturada"), trama(valor=10**50),
            trama()[:-1] + b', "version": 1}', b"x" * 2049,
        ):
            with self.subTest(datos=datos[:100]), self.assertRaises(ValueError):
                Lectura.desde_trama(datos)

    def test_integracion_fallo_y_recuperacion(self):
        monitor = self.nuevo_monitor()
        monitor.recibir(Lectura.desde_trama(trama()), T0, 10.0)
        t1 = T0 + 250_000_000
        monitor.recibir(Lectura.desde_trama(trama(secuencia=1, t_unix_ns=t1)), t1, 10.25)
        self.assertAlmostEqual(monitor.dosis_sv, 2 * 0.25 / 3600)
        t2 = t1 + 250_000_000
        lectura = Lectura.desde_trama(trama(secuencia=2, t_unix_ns=t2, estado="saturada", valor=None))
        monitor.recibir(lectura, t2, 10.50)
        self.assertFalse(monitor.diagnostico(t2, 10.50)["lectura_vigente"])
        t3 = t2 + 250_000_000
        monitor.recibir(Lectura.desde_trama(trama(secuencia=3, t_unix_ns=t3)), t3, 10.75)
        estado = monitor.diagnostico(t3, 10.75)
        self.assertTrue(estado["lectura_vigente"])
        self.assertFalse(estado["tramo_sin_fallos"])
        self.assertEqual(estado["enclavamiento"], "saturada")
        self.assertAlmostEqual(estado["dosis_observada_sv"], 2 * 0.25 / 3600)

    def test_secuencia_y_caducidad(self):
        monitor = self.nuevo_monitor()
        monitor.recibir(Lectura.desde_trama(trama()), T0, 10.0)
        t1 = T0 + 250_000_000
        monitor.recibir(Lectura.desde_trama(trama(secuencia=2, t_unix_ns=t1)), t1, 10.25)
        estado = monitor.diagnostico(t1 + 200_000_000, 12.0)
        self.assertEqual(estado["estado"], "caducada")
        self.assertEqual(estado["enclavamiento"], "discontinuidad")
        self.assertEqual(estado["dosis_observada_sv"], 0)
        monitor.recibir(Lectura.desde_trama(trama(secuencia=2, t_unix_ns=t1)), t1, 12.01)
        self.assertEqual(monitor.estado, "repetida_o_fuera_de_orden")

    def test_sello_y_fuente(self):
        monitor = self.nuevo_monitor()
        monitor.recibir(Lectura.desde_trama(trama(origen="csp_pl")), T0, 10.0)
        self.assertEqual(monitor.estado, "fuente_inesperada")
        monitor.recibir(Lectura.desde_trama(trama()), T0 - 200_000_000, 10.0)
        self.assertEqual(monitor.estado, "sello_invalido")
        monitor.recibir(Lectura.desde_trama(trama()), T0 + 2_000_000_000, 10.0)
        self.assertEqual(monitor.estado, "sello_invalido")

    def test_persistencia_y_reinicio(self):
        monitor = MonitorGamma(SONDA, "registro", self.archivo)
        try:
            monitor.recibir(Lectura.desde_trama(trama()), T0, 10.00)
            t1 = T0 + 250_000_000
            monitor.recibir(Lectura.desde_trama(trama(secuencia=1, t_unix_ns=t1)), t1, 10.25)
            with self.assertRaises(BlockingIOError):
                MonitorGamma(SONDA, "registro", self.archivo)
        finally:
            monitor.cerrar()
        reiniciado = self.nuevo_monitor()
        estado = reiniciado.diagnostico(t1, 10.25)
        self.assertAlmostEqual(estado["dosis_observada_sv"], 2 * 0.25 / 3600)
        self.assertEqual(estado["enclavamiento"], "reinicio")
        self.assertFalse(estado["lectura_vigente"])
        reiniciado.recibir(Lectura.desde_trama(trama(secuencia=1, t_unix_ns=t1)), t1, 10.30)
        self.assertEqual(reiniciado.estado, "repetida_o_fuera_de_orden")

    def test_tcp_local_fragmentos_y_desconexion(self):
        monitor = self.nuevo_monitor()
        detener = Event()
        cola = Queue()
        with socket.socket() as servidor:
            servidor.bind(("127.0.0.1", 0))
            servidor.listen()
            servidor.settimeout(2)

            def encolar(*evento):
                cola.put(evento)

            hilo = Thread(target=recibir_tcp, args=(*servidor.getsockname(), detener, encolar))
            hilo.start()
            try:
                con, _ = servidor.accept()
                with con:
                    paquete = trama(t_unix_ns=time_ns()) + b"\n"
                    con.sendall(paquete[:14])
                    con.sendall(paquete[14:] + b"malformado\n")
                    monitor.recibir(*cola.get(timeout=2))
                    self.assertEqual(monitor.estado, "valida")
                    invalido, *_ = cola.get(timeout=2)
                    self.assertEqual(invalido, "trama_invalida")
                desconexion, *_ = cola.get(timeout=2)
                self.assertEqual(desconexion, "sin_enlace")
                monitor.error_enlace(desconexion)
                self.assertEqual(monitor.enclavamiento, "sin_enlace")
            finally:
                detener.set()
                hilo.join(timeout=2)
            self.assertFalse(hilo.is_alive())


if __name__ == "__main__":
    unittest.main()
