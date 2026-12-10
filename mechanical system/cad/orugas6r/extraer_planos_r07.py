"""Extrae vistas vectoriales, cotas y cobertura de láminas desde FreeCAD."""

import argparse
from collections import defaultdict
import csv
from hashlib import file_digest, sha256
import json
from pathlib import Path

import FreeCAD as app
import Part
import TechDraw


V = app.Vector
X, Y, Z = V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)
ISO_N = V(1, -1, 1)
ISO_H = V(1, 1, 0)
MARCOS_VISTA = {
    "alzado": (X, Z, -Y),
    "planta": (X, Y, Z),
    "lateral": (Y, Z, X),
    "isometrica": (ISO_H, ISO_N.cross(ISO_H), ISO_N),
}
ENSAMBLES = {
    "ENS-00": ("Conjunto general en estiba", None),
    "ENS-01": ("Bastidor y equipos", {"Casco", "Equipos"}),
    "ENS-02": ("Tracción izquierda", {"OrugaI"}),
    "ENS-03": ("Tracción derecha", {"OrugaD"}),
    "ENS-04": ("Estabilizadores y apoyos", {"ApoyoI", "ApoyoD"}),
    "ENS-05": ("Pedestal, hombro y codo", {"Giro", "Hombro", "Codo"}),
    "ENS-06": ("Muñeca y giro de herramienta", {"Rollo", "Inclinacion"}),
    "ENS-07": ("Pinza, mordazas y portacarga", {"Brida", "Dedo1", "Dedo2", "Carga"}),
}
def huella(ruta):
    with ruta.open("rb") as archivo:
        return file_digest(archivo, "sha256").hexdigest()


def limites(forma):
    # Los modelos comerciales complejos se acotan por su envolvente CAD.
    # La optimización exacta de curvas libres puede ser costosa por cara.
    b = forma.BoundBox if len(forma.Faces) > 170 else forma.optimalBoundingBox(False, False)
    return (b.XMin, b.YMin, b.ZMin), (b.XMax, b.YMax, b.ZMax)


def vector(v):
    return tuple(round(a, 5) for a in v)


def normalizar(forma):
    """Retira la transformación rígida de montaje y lleva la caja a su datum."""
    forma = forma.copy()
    forma.Placement = app.Placement()
    minimo, _ = limites(forma)
    forma.translate(-V(*minimo))
    return forma


def misma_geometria(forma, otra):
    """Comprueba igualdad material en la misma orientación y datum."""
    if len(forma.Edges) > 140 or len(otra.Edges) > 140:
        return False
    if abs(forma.Volume - otra.Volume) > .0001:
        return False
    try:
        volumen_comun = forma.common(otra).Volume
    except (RuntimeError, Part.OCCError):
        return False
    return abs(forma.Volume - volumen_comun) <= .0001 and abs(otra.Volume - volumen_comun) <= .0001


def clasificar(fila, objeto, referencias):
    fuente_cad = getattr(objeto, "CADProveedor", "")
    ficha = getattr(objeto, "FichaProveedor", "")
    texto = f"{fila['componente']} {fila['fabricacion_o_referencia']}".casefold()
    if fuente_cad or fila["familia"] == "CAD oficial":
        return "Comercial · referencia CAD", fuente_cad
    if ficha:
        return "Comercial · interfaz nominal", ficha
    if "pololu 5703" in texto and "step original" in texto:
        return "Comercial · referencia CAD", "https://www.pololu.com/product/5703/resources"
    if "kendrion h1686" in texto or fila["id"] == "PS09":
        ficha = "https://www.kendrion.com/en/productfinder/group/product/linear-solenoids/h1686-r-f-24v-dc-100-ed"
        return "Comercial · interfaz nominal", ficha
    if fila["id"] in referencias:
        return "Comercial · interfaz nominal", getattr(referencias[fila["id"]], "CADProveedor", "")
    nombre = fila["componente"].casefold()
    titulos_compra = ("tornillo", "prisionero radial m", "arandela", "perno", "tuerca", "rodamiento", "chaveta comercial",
                     "blindaje metálico del rodamiento", "bola del rodamiento", "fijación axial m",
                     "american ring", "aro exterior ra", "aro interior ra", "aro exterior del 6004",
                     "aro interior del 6004", "aro exterior del rodamiento", "aro interior del rodamiento")
    if (nombre.startswith(titulos_compra) or "ficha comercial" in texto
            or fila["fabricacion_o_referencia"].casefold().startswith("compra")):
        return "Compra · interfaz nominal", ""
    if fila["material"] == "Conjunto":
        return "Reserva de integración", ""
    return "Fabricación · diseño AETHER", ""


def agrupar(filas, objetos, referencias):
    grupos = defaultdict(list)
    salida = []
    for fila in filas:
        id_ = fila["id"]
        forma = normalizar(objetos[id_].Shape)
        minimo, maximo = limites(forma)
        ancho = vector(V(*maximo) - V(*minimo))
        volumen = forma.Volume
        if abs(volumen - float(fila["volumen_mm3"])) > max(.001, abs(volumen)*1e-7):
            raise ValueError(f"El volumen de la pieza {id_} no coincide con la lista de materiales.")
        clase, fuente = clasificar(fila, objetos[id_], referencias)
        firma = (fila["componente"], fila["material"], fila["fabricacion_o_referencia"],
                 fila["masa_kg"], clase, fuente, ancho, round(volumen, 4),
                 len(forma.Edges), len(forma.Faces), len(forma.Solids))
        brep = sha256(forma.exportBrepToString().encode("utf-8")).hexdigest()
        anteriores = grupos[firma]
        duplicado = next((g for g in anteriores if g["brep"] == brep), None)
        evidencia = "BRep local idéntico"
        if duplicado is None:
            duplicado = next((g for g in anteriores if misma_geometria(forma, g["forma"])), None)
            evidencia = "intersección volumétrica en datum común"
        if duplicado is not None:
            duplicado["unidades"].append({"id": id_, "grupo": fila["grupo"], "equivalencia": evidencia})
            continue
        nuevo = dict(fila, forma=forma, brep=brep, tamano_mm=ancho, clase=clase, fuente=fuente,
                     unidades=[{"id": id_, "grupo": fila["grupo"], "equivalencia": "pieza de referencia"}])
        anteriores.append(nuevo)
        salida.append(nuevo)
    return salida


def curvas(grupo, deflexion):
    for arista in grupo.Edges:
        if arista.Length < 1e-5:
            continue
        puntos = [[round(p.x, 4), round(p.y, 4)] for p in arista.discretize(Deflection=deflexion)]
        if len(puntos) > 1:
            yield puntos


def proyeccion_poligonal(forma, ocultas, horizontal, normal):
    algoritmo = Part.HLRBRep.PolyAlgo()
    algoritmo.load(forma)
    algoritmo.setProjector(V(), normal, horizontal)
    algoritmo.update()
    salida = Part.HLRBRep.PolyHLRToShape(algoritmo)
    salida.hide()
    visibles = [salida.vCompound(), salida.Rg1LineVCompound(), salida.outLineVCompound()]
    ocultas = [salida.hCompound(), salida.outLineHCompound()] if ocultas else []
    return visibles, ocultas


def proyectar(forma, *, conjunto):
    vistas = {}
    poligonal = conjunto or len(forma.Edges) > 170
    deflexion = .34 if conjunto else .11
    if poligonal:
        forma = forma.cleaned()
        forma.tessellate(deflexion)
    for nombre, ejes in MARCOS_VISTA.items():
        giro = app.Rotation(*ejes, "ZXY").inverted()
        orientada = forma.copy()
        orientada.Placement = app.Placement(V(), giro) * orientada.Placement
        dibujar_ocultas = not conjunto and nombre != "isometrica"
        if poligonal:
            grupos_visibles, grupos_ocultos = proyeccion_poligonal(forma, dibujar_ocultas, ejes[0], ejes[2])
        else:
            hlr = TechDraw.projectEx(orientada, Z)
            grupos_visibles = [hlr[0], hlr[1], hlr[3]]
            grupos_ocultos = [hlr[5], hlr[8]] if dibujar_ocultas else []
        visibles = [p for grupo in grupos_visibles for p in curvas(grupo, .025)]
        ocultas = [p for grupo in grupos_ocultos for p in curvas(grupo, .04)]
        if not visibles:
            raise ValueError(f"La vista {nombre} carece de contorno.")
        mio, mao = limites(orientada)
        vistas[nombre] = dict(visibles=visibles, ocultas=ocultas, caja_mm=[mio[:2], mao[:2]],
                              metodo="poligonal" if poligonal else "contorno BRep")
    return vistas


def cilindros_internos(forma):
    filas = set()
    for cara in forma.Faces:
        cilindro = cara.Surface
        if not isinstance(cilindro, Part.Cylinder):
            continue
        u1, u2, v1, v2 = cara.ParameterRange
        u, v = (u1 + u2) / 2, (v1 + v2) / 2
        eje = cilindro.Axis
        punto = cara.valueAt(u, v) - cilindro.Center
        radial = punto - eje * punto.dot(eje)
        if radial.dot(cara.normalAt(u, v)) >= 0:
            continue
        eje_coordenado = max(range(3), key=lambda i: abs(eje[i]))
        if abs(eje[eje_coordenado]) < 1 - 1e-7:
            continue
        minimo, maximo = limites(cara)
        centro = list(vector(cilindro.Center))
        centro[eje_coordenado] = None
        ancho = round(2 * cilindro.Radius, 4)
        filas.add((eje_coordenado, tuple(centro), ancho,
                   round(minimo[eje_coordenado], 4), round(maximo[eje_coordenado], 4)))
    return [dict(eje="XYZ"[eje], centro_mm=p, diametro_mm=d, inicio_mm=a, fin_mm=b)
            for eje, p, d, a, b in sorted(filas)]


def niveles_cara(forma, tamano):
    """Localiza escalones, fondos de cajera y espesores en los ejes CAD."""
    cotas = [set() for _ in "XYZ"]
    for cara in forma.Faces:
        plano = cara.Surface
        if not isinstance(plano, Part.Plane):
            continue
        normal = plano.Axis
        eje = max(range(3), key=lambda i: abs(normal[i]))
        nivel = cara.CenterOfMass[eje]
        if abs(normal[eje]) > 1 - 1e-7 and 0.0005 < nivel < tamano[eje] - 0.0005:
            cotas[eje].add(round(nivel, 4))
    return {e: sorted(valores) for e, valores in zip("XYZ", cotas) if valores}


def fichas_oem(referencias, filas):
    """Proyecta los archivos de proveedor asociados con cuerpos de cálculo."""
    fichas = []
    for fila in filas:
        if (objeto := referencias.get(fila["id"])) is None:
            continue
        forma = normalizar(objeto.Shape)
        minimo, maximo = limites(forma)
        ficha = dict(fila, id=objeto.Name, componente=objeto.Label,
                     clase="Comercial · CAD asociado", fuente=getattr(objeto, "CADProveedor", ""),
                     tamano_mm=vector(V(*maximo)-V(*minimo)), masa_kg=float(fila["masa_kg"]),
                     vistas=proyectar(forma, conjunto=False), cilindros_mm=[],
                     fabricacion_o_referencia=f"CAD de proveedor vinculado a {fila['id']}. "
                     "La masa corresponde a la posición de la lista de materiales.",
                     unidades=[dict(id=fila["id"], grupo=fila["grupo"])])
        fichas.append(ficha)
    return fichas


def exportar(cad, bom, salida):
    sha256_cad, sha256_bom = huella(cad), huella(bom)
    with bom.open(encoding="utf-8", newline="") as archivo:
        filas = list(csv.DictReader(archivo))
    ids = [fila["id"] for fila in filas]
    if len(set(ids)) != len(ids):
        raise ValueError("Hay códigos repetidos en la lista de materiales.")
    doc = app.openDocument(str(cad))
    try:
        objetos = {o.Name: o for o in doc.Objects if "Codigo" in o.PropertiesList}
        if set(objetos) != set(ids):
            raise ValueError(f"La lista de materiales no coincide con el CAD. Diferencia: {set(objetos)^set(ids)}")
        revision = doc.Parametros.get("A1")
        referencias = {o.CuerpoDeCalculo: o for o in doc.Objects if "CuerpoDeCalculo" in o.PropertiesList}
        if not referencias.keys() <= objetos.keys():
            raise ValueError("Un CAD de proveedor apunta a una posición ausente de la lista de materiales.")
        piezas = agrupar(filas, objetos, referencias)
        print(f"{len(ids)} instalaciones, {len(piezas)} láminas de piezas/fichas.", flush=True)
        for i, pieza in enumerate(piezas, 1):
            forma = pieza.pop("forma")
            try:
                pieza["vistas"] = proyectar(forma, conjunto=False)
            except (ValueError, RuntimeError) as problema:
                raise ValueError(f"Proyección fallida para la pieza {pieza['id']}.") from problema
            pieza["cilindros_mm"] = cilindros_internos(forma)
            if pieza["clase"].startswith("Fabricación"):
                pieza["niveles_mm"] = niveles_cara(forma, pieza["tamano_mm"])
            pieza["volumen_mm3"] = float(pieza["volumen_mm3"])
            pieza["masa_kg"] = float(pieza["masa_kg"])
            if i % 25 == 0:
                print(f"Geometría de pieza {i}/{len(piezas)}", flush=True)
        complementos_oem = fichas_oem(referencias, filas)
        print(f"{len(complementos_oem)} vistas complementarias de CAD de proveedor.", flush=True)
        ensamblajes = []
        formas = {}
        for grupo in doc.Objects:
            if grupo.TypeId != "App::Part":
                continue
            marco = grupo.getGlobalPlacement()
            for objeto in grupo.Group:
                if objeto.Name in objetos:
                    forma = objeto.Shape.copy()
                    forma.Placement = marco * forma.Placement
                    formas[objeto.Name] = forma
        if set(formas) != set(ids):
            raise ValueError("Cada pieza debe pertenecer a un marco de montaje.")
        cubiertos = set().union(*(g for _,g in ENSAMBLES.values() if g is not None))
        pendientes = sorted({p["grupo"] for p in filas} - cubiertos)
        desconocidos = {f"ENS-{i:02d}": (f"Montaje {grupo}", {grupo})
                        for i, grupo in enumerate(pendientes, len(ENSAMBLES))}
        for codigo, (titulo, grupos) in (ENSAMBLES | desconocidos).items():
            seleccion = [p for p in filas if grupos is None or p["grupo"] in grupos]
            if not seleccion:
                continue
            forma = Part.makeCompound([formas[p["id"]] for p in seleccion])
            minimo, maximo = limites(forma)
            contenido = defaultdict(int)
            for p in seleccion:
                contenido[p["grupo"]] += 1
            vista = proyectar(forma, conjunto=True)
            print(f"{codigo}: {len(seleccion)} unidades, {sum(len(v['visibles']) for v in vista.values())} trazos.", flush=True)
            ensamblajes.append(dict(codigo=codigo, titulo=titulo, masa_kg=sum(float(p["masa_kg"]) for p in seleccion),
                                    dimensiones_mm=vector(V(*maximo)-V(*minimo)), grupos=dict(contenido),
                                    vistas=vista, ids=[p["id"] for p in seleccion]))
        modelo = dict(revision=revision, nombre_cad=cad.name, sha256_cad=sha256_cad,
                      sha256_bom=sha256_bom, total_instancias=len(ids), total_fichas=len(piezas),
                      estiba_deg=[float(doc.Parametros.get(f"B{i}")) for i in range(2, 8)],
                      ensamblajes=ensamblajes, piezas=piezas, referencias_oem=complementos_oem)
    finally:
        app.closeDocument(doc.Name)
    if (huella(cad), huella(bom)) != (sha256_cad, sha256_bom):
        raise ValueError("El CAD o la lista de materiales cambió durante la extracción.")
    salida.parent.mkdir(parents=True, exist_ok=True)
    salida.write_text(json.dumps(modelo, separators=(",", ":"), ensure_ascii=False)+"\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cad", type=Path, help="Ensamblaje FreeCAD nativo en posición de estiba")
    parser.add_argument("bom", type=Path, help="Lista de materiales exportada del mismo CAD")
    parser.add_argument("salida", type=Path, help="Salida JSON para generar el anexo A3")
    args = parser.parse_args()
    exportar(args.cad.resolve(), args.bom.resolve(), args.salida.resolve())
