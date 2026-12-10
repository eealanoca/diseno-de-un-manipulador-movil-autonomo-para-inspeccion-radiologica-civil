"""Geometría de referencia e interfaces en milímetros y grados."""

from hashlib import sha256
import json
import os
from math import acos, atan2, degrees, sin, pi
from pathlib import Path

ARCHIVO_CONFIG=Path(os.environ.get("AETHER_CONFIG_CAD",Path(__file__).with_name("especificacion.json")))
CONTENIDO_CONFIG=ARCHIVO_CONFIG.read_bytes()
HUELLA_CONFIG=sha256(CONTENIDO_CONFIG).hexdigest()
CONFIG=json.loads(CONTENIDO_CONFIG)
G=CONFIG["geometria_mm"]
PINZA_R03={
    "paso_correa_mm":2.0, "ancho_correa_mm":6.0, "dientes_motor":16,
    "dientes_husillo":24, "longitud_correa_mm":90.0, "paso_husillo_mm":1.5,
    "fuerza_mordaza_N":15.0, "resistencia_guia_N":3.0, "eficiencia_correa":.85,
    "inercia_reducida_kg_m2":5e-6,
    **CONFIG.get("pinza_r03",{}),
}
PASO=G["paso_eslabon"]
DIENTES=G["dientes_motriz"]
RADIO=PASO/(2*sin(pi/DIENTES))


def postura_mesa(altura_mm):
    """Rama con codo negativo y útil vertical para las dos estaciones."""
    x=CONFIG.get("alcance_mesa_mm",700)-G["hombro_x"]
    z=altura_mm+G["eje5_a_eje6"]+G["eje6_a_tcp"]-G["hombro_z"]
    a=G["largo_1"]
    b=G["largo_2"]+G["eje4_a_eje5"]
    c=(x*x+z*z-a*a-b*b)/(2*a*b)
    codo=-acos(c)
    hombro=atan2(z,x)-atan2(b*sin(codo),a+b*c)
    return [0.,degrees(hombro),degrees(codo),0.,-90-degrees(hombro+codo),0.]


def postura_preparacion():
    elevacion_plegada = [0.,129.,-105.,0.,-114.,0.]
    referencia = elevacion_plegada if CONFIG["revision"].endswith("R07") else [0.,109.,-85.,0.,-114.,0.]
    return CONFIG.get("preparacion_deg", referencia)
