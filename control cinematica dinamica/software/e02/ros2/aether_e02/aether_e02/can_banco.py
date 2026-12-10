"""Recepción de CAN clásico CubeMars MIT mediante SocketCAN de Linux."""

from dataclasses import dataclass
import errno
import json
import math
from pathlib import Path
import socket
import struct
from time import monotonic_ns, time_ns

from .cubemars import Escala, codificar_mit, estado_mit, trama_socketcan


CAN_SFF_MASK = 0x7FF
CAN_ERR_FLAG = 0x20000000
CAN_RTR_FLAG = 0x40000000
CAN_EFF_FLAG = 0x80000000
CAN_ERR_MASK = 0x1FFFFFFF
CAN_ERR_TX_TIMEOUT = 0x001
CAN_ERR_CRTL = 0x004
CAN_ERR_BUSOFF = 0x040
CAN_ERR_RESTARTED = 0x100
CAN_ERR_CRTL_OVERFLOW = 0x03
CAN_RAW_ERR_FILTER = 2
SO_TIMESTAMPNS = 35  # Linux ARM64 y x86-64.
SO_RXQ_OVFL = 40
TRAMA = struct.Struct("=IB3x8s")
FILTRO = struct.Struct("=II")
TIMESPEC = struct.Struct("@ll")
U32 = struct.Struct("=I")
MODELOS = {
    "AK70-10": (50.0, 25.0),
    "AK80-64": (8.0, 144.0),
    "AK10-9 V2.0": (50.0, 65.0),
    "AK45-10": (20.0, 8.0),
    "AK40-10": (45.5, 5.0),
}
ORUGAS = ("og_i", "og_d")
BRAZO = tuple(f"j{i}" for i in range(1, 7))


@dataclass(frozen=True)
class Actuador:
    nombre: str
    modelo: str
    id_motor: int
    id_rx: int
    escala: Escala
    longitud_rx: int
    sentido: int
    cero_rad: float
    posicion_mando: tuple[float, float]
    velocidad_mando: float
    par_mando: float


@dataclass(frozen=True)
class PerfilCan:
    actuadores: tuple[Actuador, ...]
    edad_max_ns: int
    confirmado: bool


@dataclass(frozen=True)
class MuestraCan:
    identificador: int
    payload: bytes
    instante_ns: int
    descartadas: int | None = None


@dataclass(frozen=True)
class EstadoMotor:
    posicion_rad: float
    velocidad_rad_s: float
    par_nm: float
    temperatura_c: int | None
    error: int | None
    medicion_ns: int


def leer_perfil(ruta):
    perfil = json.loads(Path(ruta).read_text(encoding="utf-8"))
    edad_ms = perfil["edad_max_ms"]
    if (type(edad_ms) not in (int, float) or not 0 < edad_ms <= 1000
            or type(perfil["confirmado"]) is not bool):
        raise ValueError("Edad máxima o estado de confirmación CAN inválido.")
    actuadores = []
    for nombre in ORUGAS + BRAZO:
        datos = perfil["actuadores"][nombre]
        id_motor, id_rx = datos["id_motor"], datos["id_rx"]
        longitud, sentido, cero = datos["longitud_rx"], datos["sentido"], datos["cero_rad"]
        if (type(id_motor) is not int or not 1 <= id_motor <= 255
                or type(id_rx) is not int or not 0 <= id_rx <= CAN_SFF_MASK
                or type(longitud) is not int or longitud not in (6, 8)
                or type(sentido) is not int or sentido not in (-1, 1)
                or type(cero) not in (int, float) or not math.isfinite(cero)):
            raise ValueError(f"Identificador, DLC o calibración inválidos para {nombre}.")
        modelo = datos["modelo"]
        velocidad, par = MODELOS[modelo]
        escala = Escala((-12.5, 12.5), (-velocidad, velocidad), (0, 500), (0, 5), (-par, par))
        inferior, superior, vmax, pmax = datos["limites_mando"]
        if not all(type(v) in (int, float) and math.isfinite(v)
                   for v in (inferior, superior, vmax, pmax)):
            raise ValueError(f"Límites de mando inválidos para {nombre}.")
        extremos = [sentido * q + cero for q in (inferior, superior)]
        if (not -12.5 <= min(extremos) <= max(extremos) <= 12.5
                or inferior > superior or not 0 < vmax <= velocidad or not 0 < pmax <= par):
            raise ValueError(f"Límites de mando inválidos para {nombre}.")
        actuadores.append(Actuador(nombre, modelo, id_motor, id_rx, escala, longitud, sentido, cero,
                                  (inferior, superior), vmax, pmax))
    if len({a.id_motor for a in actuadores}) != len(actuadores) or set(perfil["actuadores"]) != set(ORUGAS + BRAZO):
        raise ValueError("El perfil debe identificar las ocho posiciones con ID únicos.")
    return PerfilCan(tuple(actuadores), int(edad_ms * 1_000_000), perfil["confirmado"])


def trama_mit_banco(actuador, posicion, velocidad, kp, kd, par):
    """Compone una consigna para el emulador. La interfaz física queda en lectura."""
    limites = (actuador.posicion_mando, (-actuador.velocidad_mando, actuador.velocidad_mando),
               (0, 0) if actuador.nombre in ORUGAS else actuador.escala.kp, actuador.escala.kd,
               (-actuador.par_mando, actuador.par_mando))
    valores = (posicion, velocidad, kp, kd, par)
    if any(not math.isfinite(v) or not a <= v <= b for v, (a, b) in zip(valores, limites)):
        raise ValueError("Consigna fuera de los límites R07 del banco.")
    payload = codificar_mit(actuador.sentido * posicion + actuador.cero_rad,
                           actuador.sentido * velocidad, kp, kd, actuador.sentido * par,
                           actuador.escala)
    if payload[:7] == b"\xff" * 7 and payload[7] in (0xFC, 0xFD, 0xFE):
        raise ValueError("La trama coincide con una función especial del accionamiento.")
    return trama_socketcan(actuador.id_motor, payload)


def datos_socket(canal):
    almacenamiento = socket.CMSG_SPACE(TIMESPEC.size) + socket.CMSG_SPACE(U32.size)
    datos, control, banderas, _ = canal.recvmsg(TRAMA.size, almacenamiento)
    if len(datos) != TRAMA.size or banderas & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
        raise ValueError("Trama CAN truncada o de longitud incorrecta.")
    identificador, longitud, carga = TRAMA.unpack(datos)
    if longitud > 8:
        raise ValueError("DLC CAN clásico inválido.")
    instante, descartadas = None, None
    for nivel, tipo, valor in control:
        if nivel == socket.SOL_SOCKET and tipo == SO_TIMESTAMPNS:
            segundos, nanosegundos = TIMESPEC.unpack(valor)
            instante = segundos * 1_000_000_000 + nanosegundos
        if nivel == socket.SOL_SOCKET and tipo == SO_RXQ_OVFL:
            descartadas = U32.unpack(valor)[0]
    if instante is None:
        raise ValueError("Falta el sello de recepción del núcleo.")
    return MuestraCan(identificador, carga[:longitud], instante, descartadas)


def configurar_recepcion(canal):
    canal.setblocking(False)
    canal.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
    canal.setsockopt(socket.SOL_SOCKET, SO_RXQ_OVFL, 1)


def abrir_socketcan(interfaz, perfil):
    canal = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        configurar_recepcion(canal)
        mascara = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG
        filtros = b"".join(FILTRO.pack(i, mascara)
                           for i in sorted({a.id_rx for a in perfil.actuadores}))
        canal.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filtros)
        canal.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_ERR_FILTER, U32.pack(CAN_ERR_MASK))
        canal.bind((interfaz,))
    except BaseException:
        canal.close()
        raise
    return canal


class DiagnosticoCan:
    """Invalida la realimentación ante pérdidas y conserva contadores de causa."""

    def __init__(self, perfil):
        self.perfil = perfil
        self.motor = {(a.id_rx, a.id_motor): a for a in perfil.actuadores}
        self.vistos = {}
        self.fallos = {}
        self.bus_off = False
        self.error_enlace = None
        self.saturado = False
        self.descartadas = 0
        self.invalidas = 0
        self.ajenas = 0
        self.vencidas = 0
        self.errores_bus = 0
        self.bus_off_total = 0
        self.reinicios = 0
        self.saturaciones = 0

    def error_transporte(self, mensaje):
        self.error_enlace = mensaje
        self.vistos.clear()

    def error_bus(self, muestra):
        marca = muestra.identificador & CAN_ERR_MASK
        self.errores_bus += 1
        if marca & CAN_ERR_RESTARTED:
            self.bus_off = False
            self.reinicios += 1
        if marca & (CAN_ERR_TX_TIMEOUT | CAN_ERR_BUSOFF | CAN_ERR_RESTARTED):
            self.vistos.clear()
        if marca & CAN_ERR_BUSOFF:
            self.bus_off = True
            self.bus_off_total += 1
        if marca & CAN_ERR_CRTL and len(muestra.payload) > 1 and muestra.payload[1] & CAN_ERR_CRTL_OVERFLOW:
            self.remarcar_saturacion()

    def remarcar_saturacion(self):
        self.saturado = True
        self.saturaciones += 1
        self.vistos.clear()

    def aceptar(self, muestra, ahora_ns, reloj_ns):
        if muestra.descartadas is not None and muestra.descartadas != self.descartadas:
            self.descartadas = muestra.descartadas
            self.remarcar_saturacion()
        if muestra.identificador & CAN_ERR_FLAG:
            self.error_bus(muestra)
            return
        if muestra.identificador & (CAN_EFF_FLAG | CAN_RTR_FLAG) or not muestra.payload:
            self.invalidas += 1
            return
        actuador = self.motor.get((muestra.identificador, muestra.payload[0]))
        if actuador is None:
            if any(i == muestra.identificador for i, _ in self.motor):
                self.invalidas += 1
            else:
                self.ajenas += 1
            return
        if len(muestra.payload) != actuador.longitud_rx:
            self.invalidas += 1
            self.vistos.pop(actuador.nombre, None)
            return
        if self.bus_off or self.saturado:
            return
        edad = reloj_ns - muestra.instante_ns
        if not 0 <= edad <= self.perfil.edad_max_ns:
            self.vencidas += 1
            return
        _, posicion, velocidad, par = estado_mit(muestra.payload, actuador.escala)
        temperatura, error = (None, None)
        if actuador.longitud_rx == 8:
            temperatura, error = muestra.payload[6] - 40, muestra.payload[7]
        self.fallos[actuador.nombre] = error
        self.vistos[actuador.nombre] = EstadoMotor(
            actuador.sentido * (posicion - actuador.cero_rad),
            actuador.sentido * velocidad, actuador.sentido * par,
            temperatura, error, ahora_ns - edad,
        )

    def leer_pendientes(self, canal, presupuesto=64, mono=monotonic_ns, pared=time_ns):
        self.saturado = False
        for _ in range(presupuesto):
            try:
                muestra = datos_socket(canal)
            except BlockingIOError:
                break
            except ValueError:
                self.invalidas += 1
                continue
            except OSError as exc:
                self.error_transporte(errno.errorcode.get(exc.errno, str(exc)))
                break
            self.error_enlace = None
            self.aceptar(muestra, mono(), pared())
        else:
            self.remarcar_saturacion()

    def estado(self, nombre, ahora_ns):
        registro = self.vistos.get(nombre)
        if self.bus_off or self.error_enlace or self.saturado:
            return "enlace indisponible", None
        if self.fallos.get(nombre):
            return "fallo del actuador", None
        if registro is None:
            return "sin dato", None
        if not 0 <= ahora_ns - registro.medicion_ns <= self.perfil.edad_max_ns:
            return "caducado", None
        return "vigente", registro


def transmitir_banco(canal, diagnostico, actuador, valores, desde_ns, permiso, ahora_ns=None):
    """Envía una consigna una vez al emulador UNIX y descarta fallos de envío."""
    if canal.family != socket.AF_UNIX or canal.type != socket.SOCK_DGRAM or canal.getblocking():
        raise ValueError("La transmisión requiere un socket DGRAM UNIX no bloqueante de banco.")
    instante = monotonic_ns() if ahora_ns is None else ahora_ns
    vigente = 0 <= instante - desde_ns <= diagnostico.perfil.edad_max_ns
    estado, _ = diagnostico.estado(actuador.nombre, instante)
    if permiso is not True or not vigente or estado != "vigente":
        raise PermissionError("Permiso, consigna o realimentación de banco no vigentes.")
    trama = trama_mit_banco(actuador, *valores)
    try:
        if canal.send(trama) != len(trama):
            raise OSError(errno.EIO, "Envío CAN parcial.")
    except OSError as exc:
        diagnostico.error_transporte(errno.errorcode.get(exc.errno, str(exc)))
        return False
    return True
