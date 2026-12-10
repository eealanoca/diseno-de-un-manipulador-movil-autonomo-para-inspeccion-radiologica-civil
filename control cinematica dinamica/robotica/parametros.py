"""Parámetros de C0696 obtenidos del concepto aprobado y supuestos identificados."""

import json
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from robotica.cinematica import Geometria, rot_y

RAIZ = Path(__file__).resolve().parents[2]


@dataclass(frozen=True)
class Cuerpo:
    masa: float
    com: np.ndarray
    inercia: np.ndarray


@dataclass(frozen=True)
class Modelo:
    geo: Geometria
    cuerpos: tuple
    carga: Cuerpo
    inercia_rueda: float
    motor: dict
    contacto: dict
    semilla: int


def caja(masa, centro, lados):
    cuadrados = np.square(lados)
    return Cuerpo(masa, np.asarray(centro, dtype=float),
                  np.diag(masa/12 * (np.sum(cuadrados) - cuadrados)))


def tubo(largo, lado, espesor, densidad):
    interno = lado - 2*espesor
    masa = largo * densidad * (lado**2 - interno**2)
    lado_equivalente2 = lado**2 + interno**2
    return Cuerpo(masa, np.array([largo/2, 0, 0]),
                  masa / 12 * np.diag([2*lado_equivalente2,
                                       largo**2+lado_equivalente2,
                                       largo**2+lado_equivalente2]))


def agrupar(*cuerpos):
    masa = sum(c.masa for c in cuerpos)
    centro = sum(c.masa*c.com for c in cuerpos) / masa
    I = np.zeros((3, 3))
    for c in cuerpos:
        delta = c.com - centro
        I += c.inercia + c.masa*((delta @ delta)*np.eye(3) - np.outer(delta, delta))
    return Cuerpo(masa, centro, I)


def cargar_modelo(raiz=RAIZ):
    def leer(relativa):
        return json.loads((raiz / relativa).read_text(encoding="utf-8"))

    concepto = leer("diseno/arquitectura_seleccionada.json")
    opciones = leer("diseno/conceptos.json")
    caso = leer("escenarios/recinto.json")
    nuevos = leer("robotica/parametros_fase6.json")
    if (nuevos["arquitectura"] != concepto["id"]
            or nuevos["revision_recinto"] != caso["revision"]
            or concepto["brazo"] != "4R" or concepto["locomocion"] != "diferencial"):
        raise ValueError("La arquitectura o la revisión difieren de C0696.")
    geo5, operacion = opciones["geometria"], opciones["operacion"]
    locomocion = opciones["locomocion"][concepto["locomocion"]]
    transmision = opciones["transmisiones"][concepto["transmision"]]
    perfil = opciones["materiales"][concepto["eslabones"]]
    placa = opciones["materiales"][concepto["placa"]]
    dimensiones = nuevos["cajas_inerciales_m"]
    largo, ancho, z = geo5["largo_m"], concepto["ancho_m"], concepto["altura_m"]
    a = geo5["avance_mastil_m"]
    geo = Geometria(np.array([a, 0., z]), np.r_[concepto["eslabones_m"], geo5["offset_tcp_m"]],
                    np.deg2rad([nuevos["limite_giro_deg"], *geo5["limites_pitch_deg"]]),
                    locomocion["radio_rueda_m"], ancho - nuevos["ancho_rueda_m"],
                    operacion["g_m_s2"])
    l1, l2, lt = geo.largos

    def perfil_tubo(longitud):
        return tubo(longitud, perfil["lado_tubo_m"], perfil["pared_tubo_m"], perfil["densidad_kg_m3"])

    espesor = placa["espesor_placa_m"]
    m_rot = nuevos["masa_carcasa_giratoria_kg"]
    z_mid = (z+0.17)/2
    p_mastil = np.array([a, 0, z_mid])
    mastil = perfil_tubo(z-0.17)
    R = rot_y(-np.pi/2)
    base = agrupar(
        caja(locomocion["masa_kg"], [0, 0, 0.10], dimensiones["traccion"]),
        caja(operacion["masa_bateria_kg"], [-0.095, 0, 0.115], dimensiones["bateria"]),
        caja(operacion["masa_electronica_kg"], [-0.04, 0, 0.14], dimensiones["electronica"]),
        caja(operacion["masa_herrajes_kg"], [0, 0, 0.14], dimensiones["herrajes"]),
        caja(placa["densidad_kg_m3"]*largo*ancho*espesor, [0, 0, 0.17], [largo, ancho, espesor]),
        Cuerpo(mastil.masa, p_mastil, R @ mastil.inercia @ R.T),
        caja(transmision["masa_mastil_kg"]-m_rot, p_mastil, dimensiones["actuador_fijo"]),
    )
    giro = caja(m_rot, [0, 0, z_mid-z], dimensiones["carcasa_giratoria"])
    primero = agrupar(perfil_tubo(l1),
                      caja(transmision["masa_codo_kg"], [l1, 0, 0], dimensiones["actuador_codo"]))
    segundo = agrupar(perfil_tubo(l2),
                      caja(transmision["masa_muneca_kg"], [l2, 0, 0], dimensiones["actuador_muneca"]))
    herramienta = caja(operacion["masa_pinza_kg"], [lt/2, 0, 0], dimensiones["pinza"])
    bloque = caja(caso["pieza"]["masa_kg"], [lt, 0, 0], caso["pieza"]["dimensiones_m"])
    orientacion = rot_y(-np.pi/2)
    carga = agrupar(herramienta, Cuerpo(bloque.masa, bloque.com,
                                       orientacion @ bloque.inercia @ orientacion.T))
    motor = {k: np.asarray(v, dtype=float) if isinstance(v, list) and k != "canales" else v
             for k, v in nuevos["electromecanica"].items()}
    return Modelo(geo, (base, giro, primero, segundo, herramienta), carga,
                  nuevos["masa_rueda_kg_para_inercia_giro"]*geo.radio**2/2,
                  motor, nuevos["contacto"], nuevos["semilla_verificacion"])


def cargar_modelo_cad(ruta, raiz=RAIZ):
    """Conserva la actuación nominal y reemplaza los cuerpos por una revisión CAD en SI."""
    datos = json.loads(Path(ruta).read_text(encoding="utf-8"))
    marcos = ("Base", "Giro", "Hombro", "Codo", "Muneca")
    if (not datos["revision"].startswith("C0696-") or datos["unidades"] != "SI"
            or tuple(datos["marcos"]) != marcos or len(datos["cuerpos"]) != len(marcos)):
        raise ValueError("La revisión CAD no describe C0696 ni sus marcos dinámicos.")

    def cuerpo(fila):
        masa = float(fila["masa"])
        com = np.array(fila["com"], dtype=float)
        tensor = np.array(fila["inercia"], dtype=float)
        if (not np.isfinite(masa) or masa <= 0 or com.shape != (3,) or tensor.shape != (3, 3)
                or not np.isfinite(com).all() or not np.allclose(tensor, tensor.T, atol=1e-12)
                or np.min(np.linalg.eigvalsh(tensor)) <= 0):
            raise ValueError("Propiedades inerciales CAD inválidas.")
        return Cuerpo(masa, com, tensor)

    base = cargar_modelo(raiz)
    g = datos["geometria"]
    geo = Geometria(np.array(g["hombro"]), np.array(g["largos"]), np.array(g["limites"]),
                    float(g["radio"]), float(g["via"]), float(g["g"]))
    ruedas = [datos["inercia_giro_ruedas"][lado] for lado in ("RuedaIzquierda", "RuedaDerecha")]
    if min(ruedas) <= 0 or not np.isclose(*ruedas, rtol=1e-10):
        raise ValueError("Se requiere un par nominal de ruedas simétricas.")
    actuacion = datos["actuacion_mecanica"]
    if actuacion["canales"] != base.motor["canales"]:
        raise ValueError("El CAD usa un orden incompatible de actuadores.")
    motor = {**base.motor}
    for nombre in ("reduccion", "inercia_rotor_kg_m2"):
        motor[nombre] = np.array(actuacion[nombre], dtype=float)
        if motor[nombre].shape != (6,) or not np.all(motor[nombre] > 0):
            raise ValueError(f"Datos de actuación CAD inválidos: {nombre}.")
    return replace(base, geo=geo, motor=motor, cuerpos=tuple(map(cuerpo, datos["cuerpos"])),
                   carga=cuerpo(datos["herramienta_con_carga"]), inercia_rueda=float(ruedas[0]))


def exportar_parametros(modelo):
    """Tablas numéricas transferibles a MATLAB y a la memoria de cálculo."""
    geo = modelo.geo

    def fila(c):
        return {"masa": c.masa, "com": c.com.tolist(), "inercia": c.inercia.tolist()}

    return {
        "geometria": {k: v.tolist() if isinstance(v, np.ndarray) else v
                      for k, v in vars(geo).items()},
        "cuerpos": [fila(c) for c in modelo.cuerpos],
        "herramienta_con_carga": fila(modelo.carga),
        "inercia_rueda": modelo.inercia_rueda,
        "motor": {k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in modelo.motor.items()},
        "contacto": modelo.contacto,
    }
