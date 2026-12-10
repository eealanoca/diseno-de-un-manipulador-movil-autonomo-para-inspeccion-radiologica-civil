"""Mide la estiba nativa y el despeje de la maniobra hasta preparación."""

import argparse
from hashlib import sha256
from itertools import combinations
import json
from math import hypot
from pathlib import Path
import sys

RAIZ = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(RAIZ))

from cad.orugas6r.conjunto import V, app, guardar_json
from cad.orugas6r.geometria import CONFIG, HUELLA_CONFIG, postura_preparacion
from verificar import UMBRAL, interferencias, mesas_en_base


def centro_de_masa(documento, cuerpos):
    masa = sum(datos["masa"] for datos in cuerpos.values())
    momento = V(0, 0, 0)
    for nombre, datos in cuerpos.items():
        marco = documento.getObject(nombre).getGlobalPlacement()
        centro_local = V(*(1000 * coordenada for coordenada in datos["com"]))
        momento += marco.multVec(centro_local) * datos["masa"]
    return masa, list(momento / masa)


def verificar(archivo, propiedades, salida, muestras):
    if muestras < 2:
        raise ValueError("La transición requiere dos posiciones o más.")
    datos = json.loads(propiedades.read_text(encoding="utf-8"))
    if datos["configuracion_sha256"] != HUELLA_CONFIG:
        raise ValueError("La configuración no coincide con las propiedades CAD.")
    documento = app.openDocument(str(archivo))
    try:
        if datos["revision"] != documento.Parametros.get("A1"):
            raise ValueError("El ensamblaje y las propiedades pertenecen a revisiones distintas.")
        grupos_moviles = {junta["nombre"] for junta in datos["juntas"]} | {"Dedo1", "Dedo2", "Carga"}
        piezas = {
            objeto.Name: (objeto.Shape.copy(), grupo)
            for grupo in documento.Objects if grupo.TypeId == "App::Part"
            for objeto in grupo.Group if "Codigo" in objeto.PropertiesList
        }
        moviles = [codigo for codigo, (_, grupo) in piezas.items() if grupo.Name in grupos_moviles]

        def forma_global(codigo):
            local, grupo = piezas[codigo]
            forma = local.copy()
            forma.Placement = grupo.getGlobalPlacement() * local.Placement
            return forma

        formas = {codigo: forma_global(codigo) for codigo in piezas}
        cuna = [codigo for codigo in formas if codigo in ("CU04ID", "CU04DD")]
        if len(cuna) != 2:
            raise ValueError("Se requieren ambos asientos secundarios de cuna.")
        centro_carga = list(documento.Carga.getGlobalPlacement().Base)
        altura = max(solid.BoundBox.ZMax for solid in formas.values())
        radio = max(
            hypot(x, y)
            for forma in formas.values()
            for b in (forma.BoundBox,)
            for x in (b.XMin, b.XMax)
            for y in (b.YMin, b.YMax)
        )
        masa, centro = centro_de_masa(documento, datos["cuerpos"])
        holgura = min(formas["Pieza"].distToShape(formas[codigo])[0] for codigo in cuna)
        origen = [float(documento.Parametros.get(f"B{j}")) for j in range(2, 8)]
        if any(abs(a - b) > 1e-8 for a, b in zip(origen, CONFIG["estiba_deg"])):
            raise ValueError("La posición guardada no es la estiba de la configuración.")

        destino = postura_preparacion()
        recorrido = [sorted((a, b)) for a, b in zip(origen, destino)]
        if any(a < minimo or b > maximo
               for (a, b), (minimo, maximo) in zip(recorrido, CONFIG["limites_deg"])):
            raise ValueError("La transición rebasa un límite angular del ensamblaje.")
        fijas = {codigo: forma for codigo, forma in formas.items() if codigo not in moviles}
        if datos["revision"].endswith(("R05","R06","R07")):
            documento.Parametros.set("B13","1")
            documento.Parametros.set("B14","1")
            documento.recompute()
            fijas = {codigo: forma_global(codigo) for codigo in fijas}
        pares = [
            (a, b) for a, b in combinations(piezas, 2)
            if (a in moviles or b in moviles) and piezas[a][1] != piezas[b][1]
        ]
        mesas = mesas_en_base()
        errores = []
        for i in range(muestras):
            u = i / (muestras - 1)
            progreso = u**3 * (10 - 15 * u + 6 * u**2)
            for j, (a, b) in enumerate(zip(origen, destino), 2):
                documento.Parametros.set(f"B{j}", str(a + progreso * (b - a)))
            documento.recompute()
            movidas = {codigo: forma_global(codigo) for codigo in moviles}
            hallazgos = interferencias(fijas | movidas, pares)
            hallazgos += interferencias(movidas | mesas, ((a, b) for a in movidas for b in mesas))
            if hallazgos:
                errores.append({"muestra": i, "cruces": hallazgos})
    finally:
        app.closeDocument(documento.Name)

    resultado = {
        "revision": datos["revision"],
        "sha256_cad": sha256(archivo.read_bytes()).hexdigest(),
        "masa_con_carga_kg": masa,
        "estiba_deg": origen,
        "preparacion_deg": destino,
        "recorrido_articular_deg": recorrido,
        "altura_max_mm": altura,
        "radio_horizontal_conservador_mm": radio,
        "centro_masa_mm": centro,
        "centro_portacarga_mm": centro_carga,
        "holgura_asientos_cuna_mm": holgura,
        "muestras_transicion": muestras,
        "umbral_interferencia_mm3": UMBRAL,
        "mesas": list(mesas),
        "interferencias_transicion": errores,
    }
    guardar_json(salida, resultado)
    print(json.dumps(resultado, ensure_ascii=False, indent=2), flush=True)
    if errores or radio > CONFIG.get("radio_estiba_max_mm",300) or holgura < 2.99:
        raise ValueError("La estiba o su transición excede los criterios geométricos.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archivo", type=Path, help="Ensamblaje nativo en estiba.")
    p.add_argument("propiedades", type=Path)
    p.add_argument("salida", type=Path)
    p.add_argument("--muestras", type=int, default=25)
    a = p.parse_args()
    verificar(a.archivo.resolve(), a.propiedades.resolve(), a.salida.resolve(), a.muestras)
