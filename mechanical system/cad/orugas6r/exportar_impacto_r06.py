"""Extrae de FreeCAD las envolventes de contacto de la herramienta y de la mesa."""

import argparse
from hashlib import file_digest
import json
from math import hypot, pi, sqrt
from pathlib import Path

from conjunto import app, guardar_json
from dimensionamiento_pinza_r04 import retencion
from valores_pinza_r04 import ANCHO_LLAVE_MM, CHAFLAN_LLAVE_MM, LONGITUD_LLAVE_MM, PROYECCION_LLAVE_MM
from verificar import limites, mesas_en_base


def envolvente(documento, marco, objetos):
    """Caja alineada con el marco local de la pieza de contacto, en SI."""
    inversa = documento.getObject(marco).getGlobalPlacement().inverse()
    posiciones = {objeto.Name: grupo.getGlobalPlacement() for grupo in documento.Objects
                  if grupo.TypeId == "App::Part"
                  for objeto in grupo.Group if "Codigo" in objeto.PropertiesList}
    cajas = []
    for codigo in objetos:
        forma = documento.getObject(codigo).Shape.copy()
        forma.Placement = inversa * posiciones[codigo] * forma.Placement
        cajas.append(limites(forma))
    return convertir_caja([min(c[i] for c in cajas) for i in range(3)] +
                          [max(c[i] for c in cajas) for i in range(3, 6)])


def convertir_caja(cotas):
    return {"centro_m": [(cotas[i] + cotas[i + 3]) / 2000 for i in range(3)],
            "dimensiones_m": [(cotas[i + 3] - cotas[i]) / 1000 for i in range(3)]}


def interfaz(masas):
    masa_herramienta = masas["Brida"]["masa"]
    centro_herramienta = 1000 * hypot(*masas["Brida"]["com"])
    masa = masas["Carga"]["masa"]

    def balance(fuerza):
        return retencion(masa, fuerza / masa - 9.80665, masa_herramienta,
                         centro_herramienta, tornilleria_MPa=640)

    def umbral(factor, engrane):
        inferior, superior = masa * 9.80665, 1000.0
        for _ in range(45):
            fuerza = (inferior + superior) / 2
            try:
                estado = balance(fuerza)
                valido = estado["factor_fluencia_minimo"] >= factor and estado["engrane_minimo_mm"] >= engrane
            except ValueError:
                valido = False
            if valido:
                inferior = fuerza
            else:
                superior = fuerza
        return inferior

    diametro, luz, a, b = 6., 172., 26., 146.
    inercia = pi * diametro**4 / 64
    rigidez = 1000 * 3 * 193000 * inercia * luz / (a**2 * b**2)
    brazo_llave = hypot(LONGITUD_LLAVE_MM, ANCHO_LLAVE_MM) / 2000
    factor_amortiguamiento = .10
    rigidez_giro = [rigidez * brazo**2 for brazo in (.06, brazo_llave, .06)]
    admisible = umbral(3., 2.5)
    comprobaciones = balance(admisible)["comprobaciones"]
    pieza_limite = min(comprobaciones, key=lambda k: comprobaciones[k]["factor_fluencia"])
    guia = comprobaciones["flexion_guia_acero"]
    return {"masa_carga_kg": masa, "fuerza_admisible_N": admisible,
            "umbral_fluencia_o_engrane_N": umbral(1., 0.),
            "pieza_limitante_fluencia_en_umbral": pieza_limite,
            "codigos_CAD_guias": ["PI051", "PI052"],
            "guia_fluencia_MPa": guia["limite_elastico_adoptado_MPa"],
            "guia_flexion_MPa_por_N": guia["tension_equivalente_MPa"] / admisible,
            "rigidez_translacion_N_m": rigidez,
            "amortiguamiento_translacion_N_s_m": 2 * factor_amortiguamiento * sqrt(rigidez * masa),
            "rigidez_giro_Nm_rad": rigidez_giro,
            "amortiguamiento_giro_Nms_rad": [2 * factor_amortiguamiento * sqrt(k * masas["Carga"]["inercia"][i][i])
                                            for i, k in enumerate(rigidez_giro)],
            "brazo_par_minimo_m": ANCHO_LLAVE_MM / 1000,
            "solape_minimo_exigido_mm": 2.5,
            "solape_inicial_mm": PROYECCION_LLAVE_MM - CHAFLAN_LLAVE_MM - .35,
            "espesor_diente_x_mm": LONGITUD_LLAVE_MM,
            "espesor_diente_z_mm": ANCHO_LLAVE_MM}


def exportar(cad, salida):
    with cad.open("rb") as archivo:
        huella = file_digest(archivo, "sha256").hexdigest()
    documento = app.openDocument(str(cad))
    try:
        # El portacarga y las dos mordazas tienen sus propios contactos. La
        # caja de cada mordaza abarca la llave, la placa y las cabezas visibles.
        piezas = {"izquierda": ["PI071", "PI081", "PI2311", "PI2312"],
                  "derecha": ["PI072", "PI082", "PI2321", "PI2322"],
                  "portacarga": ["Pieza", "PC01"]}
        serie = cad.stem.split("-")[-1].lower()
        propiedades = json.loads((cad.parent / f"propiedades_{serie}.json").read_text(encoding="utf-8"))
        if serie=="r07":
            from cad.orugas6r.pinza_r07 import interfaz_pinza_r07
            piezas.update(izquierda=["PI071"], derecha=["PI072"])
            datos_interfaz=interfaz_pinza_r07(propiedades["cuerpos"])
            asiento=datos_interfaz.pop("asiento")
        else:
            datos_interfaz=interfaz(propiedades["cuerpos"])
        resultado = {"archivo_CAD": cad.name, "sha256_CAD": huella,
                     "interfaz": datos_interfaz, "contactos": {}, "mesas": {}}
        if serie=="r07":
            resultado["asiento"]=asiento
        for nombre, codigos in piezas.items():
            marco = "Carga" if nombre == "portacarga" else "Brida"
            resultado["contactos"][nombre] = {"marco": marco, "objetos": codigos,
                                                **envolvente(documento, marco, codigos)}
        for nombre, forma in mesas_en_base().items():
            resultado["mesas"][nombre] = convertir_caja(limites(forma))
        guardar_json(salida, resultado)
    finally:
        app.closeDocument(documento.Name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cad", type=Path)
    parser.add_argument("salida", type=Path)
    opciones = parser.parse_args()
    exportar(opciones.cad.resolve(), opciones.salida.resolve())
