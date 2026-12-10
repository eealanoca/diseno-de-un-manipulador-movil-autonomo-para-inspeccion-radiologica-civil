"""Recepción y vigilancia de telemetría gamma en el formato propio de AETHER."""

from dataclasses import dataclass
import fcntl
import json
from math import isfinite
import os
from pathlib import Path
import socket
from tempfile import NamedTemporaryFile
from time import monotonic, time_ns


MAX_TRAMA = 2048  # bytes, sin el salto de línea
FACTOR_SV_H = {"Sv/h": 1.0, "mSv/h": 1e-3, "uSv/h": 1e-6}
ESTADOS_SONDA = {"valida", "saturada", "sin_lectura", "fallo"}
ORIGENES = {"registro", "csp_pl"}
CAMPOS = {"version", "sonda", "origen", "sesion", "secuencia",
          "t_unix_ns", "unidad", "valor", "estado"}


def identificador(texto):
    return isinstance(texto, str) and 0 < len(texto) <= 80 and texto.isascii() and texto.isprintable()


def entero_no_negativo(valor):
    return type(valor) is int and 0 <= valor < 2**63


def objeto_sin_repeticiones(pares):
    datos = dict(pares)
    if len(datos) != len(pares):
        raise ValueError("clave JSON repetida")
    return datos


@dataclass(frozen=True)
class Lectura:
    sonda: str
    origen: str
    sesion: str
    secuencia: int
    t_unix_ns: int
    estado: str
    tasa_sv_h: float | None

    @classmethod
    def desde_trama(cls, trama):
        if not trama or len(trama) > MAX_TRAMA:
            raise ValueError("longitud de trama inválida")
        try:
            datos = json.loads(trama.decode("utf-8"), object_pairs_hook=objeto_sin_repeticiones)
        except (UnicodeError, ValueError, RecursionError) as error:
            raise ValueError("JSON inválido") from error
        if not isinstance(datos, dict) or datos.keys() != CAMPOS:
            raise ValueError("campos inválidos")
        if type(datos["version"]) is not int or datos["version"] != 1:
            raise ValueError("versión desconocida")
        if not identificador(datos["sonda"]) or not identificador(datos["sesion"]):
            raise ValueError("identificador inválido")
        if (not isinstance(datos["origen"], str) or datos["origen"] not in ORIGENES
                or not isinstance(datos["estado"], str) or datos["estado"] not in ESTADOS_SONDA
                or not isinstance(datos["unidad"], str) or datos["unidad"] not in FACTOR_SV_H):
            raise ValueError("origen, estado o unidad desconocidos")
        if not entero_no_negativo(datos["secuencia"]) or not entero_no_negativo(datos["t_unix_ns"]):
            raise ValueError("secuencia o fecha fuera de intervalo")

        valor = datos["valor"]
        estado = datos["estado"]
        tasa = None
        if estado == "valida":
            if type(valor) is int and not entero_no_negativo(valor):
                raise ValueError("valor fuera de intervalo")
            if type(valor) not in (int, float) or not isfinite(valor) or valor < 0:
                raise ValueError("valor inválido")
            tasa = valor * FACTOR_SV_H[datos["unidad"]]
            # En el techo no hay margen para distinguir una lectura recortada.
            if tasa >= 1000.0:
                tasa, estado = None, "saturada"
            elif tasa < 0.001:
                tasa, estado = None, "fuera_de_rango"
        elif valor is not None:
            raise ValueError("un estado inválido debe transmitir valor nulo")
        return cls(datos["sonda"], datos["origen"], datos["sesion"], datos["secuencia"],
                   datos["t_unix_ns"], estado, tasa)


class MonitorGamma:
    """Vigila el reloj remoto, el enlace local y la continuidad de la exposición."""

    def __init__(self, sonda, origen, archivo, caducidad=1.5, tolerancia_reloj=0.10):
        if (not identificador(sonda) or origen not in ORIGENES
                or not isfinite(caducidad) or not 0 < caducidad <= 60
                or not isfinite(tolerancia_reloj) or not 0 <= tolerancia_reloj <= caducidad):
            raise ValueError("parámetros de monitor inválidos")
        self.sonda = sonda
        self.origen = origen
        self.caducidad = caducidad
        self.tolerancia_reloj = tolerancia_reloj
        self.archivo = Path(archivo)
        self.ultima = None
        self.recepcion = None
        self.estado = "sin_dato"
        self.dosis_sv = 0.0
        self.enclavamiento = None
        self.cursor = None
        self.archivo.parent.mkdir(parents=True, exist_ok=True)
        ruta_cerrojo = self.archivo.with_name(self.archivo.name + ".lock")
        self.cerrojo = os.open(ruta_cerrojo, os.O_CREAT | os.O_RDWR, 0o600)
        try:
            fcntl.flock(self.cerrojo, fcntl.LOCK_EX | fcntl.LOCK_NB)
            if self.archivo.exists():
                self._restaurar()
                if self.cursor is not None:
                    self._interrumpir("reinicio", enclavar=True)
            else:
                self._guardar()
        except Exception:
            self.cerrar()
            raise

    def cerrar(self):
        os.close(self.cerrojo)

    def _restaurar(self):
        datos = json.loads(self.archivo.read_text(encoding="utf-8"))
        if datos["version"] != 1 or datos["sonda"] != self.sonda or datos["origen"] != self.origen:
            raise ValueError("estado persistente de otra configuración")
        dosis = datos["dosis_observada_sv"]
        if type(dosis) not in (int, float) or not 0 <= dosis < float("inf"):
            raise ValueError("dosis persistente inválida")
        cursor = datos["cursor"]
        if cursor is not None and (
            not isinstance(cursor, list) or len(cursor) != 3 or not identificador(cursor[0])
            or not entero_no_negativo(cursor[1]) or not entero_no_negativo(cursor[2])
        ):
            raise ValueError("cursor persistente inválido")
        fallo = datos["enclavamiento"]
        if fallo is not None and not identificador(fallo):
            raise ValueError("enclavamiento persistente inválido")
        self.dosis_sv, self.cursor, self.enclavamiento = dosis, cursor, fallo

    def _guardar(self):
        datos = {
            "version": 1, "sonda": self.sonda, "origen": self.origen,
            "dosis_observada_sv": self.dosis_sv, "cursor": self.cursor,
            "enclavamiento": self.enclavamiento,
        }
        temporal = None
        try:
            with NamedTemporaryFile("w", encoding="utf-8", dir=self.archivo.parent,
                                    prefix=f".{self.archivo.name}.", delete=False) as salida:
                temporal = Path(salida.name)
                json.dump(datos, salida, allow_nan=False)
                salida.write("\n")
                salida.flush()
                os.fsync(salida.fileno())
            os.replace(temporal, self.archivo)
            directorio = os.open(self.archivo.parent, os.O_DIRECTORY)
            try:
                os.fsync(directorio)
            finally:
                os.close(directorio)
        finally:
            if temporal is not None:
                temporal.unlink(missing_ok=True)

    def _interrumpir(self, estado, enclavar):
        self.ultima = None
        self.estado = estado
        if enclavar and self.enclavamiento is None:
            self.enclavamiento = estado
            self._guardar()

    def error_enlace(self, estado):
        self._interrumpir(estado, enclavar=self.cursor is not None or estado != "sin_enlace")

    def recibir(self, lectura, recibido_ns, recibido_mono):
        if lectura.sonda != self.sonda or lectura.origen != self.origen:
            self.error_enlace("fuente_inesperada")
            return
        antiguedad = (recibido_ns - lectura.t_unix_ns) * 1e-9
        if not -self.tolerancia_reloj <= antiguedad <= self.caducidad:
            self.error_enlace("sello_invalido")
            return
        previo = self.cursor
        if previo is not None:
            mismo = previo[0] == lectura.sesion
            if lectura.t_unix_ns <= previo[2] or (mismo and lectura.secuencia <= previo[1]):
                self.error_enlace("repetida_o_fuera_de_orden")
                return
            if not mismo or lectura.secuencia != previo[1] + 1:
                self._interrumpir("discontinuidad", enclavar=True)
            elif (lectura.t_unix_ns - previo[2]) * 1e-9 > self.caducidad:
                self._interrumpir("caducada", enclavar=True)
            elif self.recepcion is not None and recibido_mono - self.recepcion > self.caducidad:
                self._interrumpir("caducada", enclavar=True)

        self.cursor = [lectura.sesion, lectura.secuencia, lectura.t_unix_ns]
        self.recepcion = recibido_mono
        self.estado = lectura.estado
        if lectura.tasa_sv_h is None:
            self._interrumpir(lectura.estado, enclavar=True)
        else:
            if self.ultima is not None:
                dt = (lectura.t_unix_ns - self.ultima.t_unix_ns) * 1e-9
                self.dosis_sv += (self.ultima.tasa_sv_h + lectura.tasa_sv_h) * dt / 7200.0
            self.ultima = lectura
        self._guardar()

    def diagnostico(self, ahora_ns, ahora_mono):
        edad = None if self.recepcion is None else ahora_mono - self.recepcion
        if self.ultima is not None:
            edad_fuente = (ahora_ns - self.ultima.t_unix_ns) * 1e-9
            if not (-self.tolerancia_reloj <= edad_fuente <= self.caducidad
                    and 0 <= edad <= self.caducidad):
                self._interrumpir("caducada", enclavar=True)
        return {
            "estado": self.estado, "origen": self.origen, "sonda": self.sonda,
            "edad_recepcion_s": edad, "dosis_observada_sv": self.dosis_sv,
            "enclavamiento": self.enclavamiento, "lectura_vigente": self.ultima is not None,
            "tramo_sin_fallos": self.ultima is not None and self.enclavamiento is None,
            "tasa_sv_h": None if self.ultima is None else self.ultima.tasa_sv_h,
            "t_unix_ns": None if self.cursor is None else self.cursor[2],
            "secuencia": None if self.cursor is None else self.cursor[1],
        }


def recibir_tcp(host, puerto, detener, registrar):
    """Entrega eventos cronológicos. Cada trama se valida antes de encolarla."""
    while not detener.is_set():
        try:
            with socket.create_connection((host, puerto), timeout=0.25) as conexion:
                sobrante = bytearray()
                while not detener.is_set():
                    try:
                        bloque = conexion.recv(MAX_TRAMA)
                    except socket.timeout:
                        continue
                    if not bloque:
                        break
                    sobrante.extend(bloque)
                    while (fin := sobrante.find(b"\n")) >= 0:
                        trama = bytes(sobrante[:fin])
                        del sobrante[:fin + 1]
                        try:
                            lectura = Lectura.desde_trama(trama)
                        except ValueError:
                            lectura = "trama_invalida"
                        registrar(lectura, time_ns(), monotonic())
                    if len(sobrante) > MAX_TRAMA:
                        registrar("trama_invalida", time_ns(), monotonic())
                        break
        except OSError:
            pass
        if not detener.is_set():
            registrar("sin_enlace", time_ns(), monotonic())
        detener.wait(0.25)
