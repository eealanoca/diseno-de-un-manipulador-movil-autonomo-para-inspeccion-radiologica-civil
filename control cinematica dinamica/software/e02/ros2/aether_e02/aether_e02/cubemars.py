"""Codificación MIT de CubeMars AK 2.0 con escalas declaradas por modelo y firmware."""
from dataclasses import dataclass
import math
import struct


@dataclass(frozen=True)
class Escala:
    posicion: tuple
    velocidad: tuple
    kp: tuple
    kd: tuple
    par: tuple


def _campo(x, limites, bits):
    a,b=limites
    if not all(map(math.isfinite,(x,a,b))) or a>=b:
        raise ValueError("Dominio de escala o valor de mando inválido.")
    return round((min(max(x,a),b)-a)*((1<<bits)-1)/(b-a))


def codificar_mit(q,v,kp,kd,tau,escala):
    p=_campo(q,escala.posicion,16)
    v=_campo(v,escala.velocidad,12)
    k=_campo(kp,escala.kp,12)
    d=_campo(kd,escala.kd,12)
    t=_campo(tau,escala.par,12)
    return bytes((p>>8,p&255,v>>4,((v&15)<<4)|(k>>8),k&255,d>>4,((d&15)<<4)|(t>>8),t&255))


def trama_socketcan(id_can,payload):
    if not 1<=id_can<=0x7ff or len(payload)!=8:
        raise ValueError("Se requiere un ID CAN estándar y ocho bytes.")
    return struct.pack("=IB3x8s",id_can,8,payload)


def _float(raw,limites,bits):
    a,b=limites
    return a+(b-a)*raw/((1<<bits)-1)


def estado_mit(payload,escala):
    if len(payload) not in (6,8):
        raise ValueError("Longitud inesperada de respuesta MIT.")
    n,qh,ql,vh,vt,tl=payload[:6]
    return (n,_float(qh<<8|ql,escala.posicion,16),
            _float(vh<<4|vt>>4,escala.velocidad,12),
            _float((vt&15)<<8|tl,escala.par,12))
