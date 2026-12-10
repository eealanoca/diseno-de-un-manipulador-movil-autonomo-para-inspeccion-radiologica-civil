"""Prepara puntos para SimSolid y convierte sus lecturas de von Mises a VTU."""

import argparse
import csv
import math
from pathlib import Path
import random
import struct
from xml.etree import ElementTree as xml


FACETA_STL = struct.Struct("<12fH")


def leer_facetas(entrada):
    entrada.seek(84)
    while bloque := entrada.read(FACETA_STL.size * 16384):
        for datos in FACETA_STL.iter_unpack(bloque):
            yield datos[3:6], datos[6:9], datos[9:12]


def area_faceta(faceta):
    a, b, c = faceta
    ux, uy, uz = (b[i] - a[i] for i in range(3))
    vx, vy, vz = (c[i] - a[i] for i in range(3))
    return 0.5 * math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx)


def preparar_puntos(stl, cantidad):
    """Distribuye consultas por área sobre un STL binario nominal en mm."""
    aleatorio = random.Random(0)
    with stl.open("rb") as entrada:
        cabecera = entrada.read(84)
        if len(cabecera) != 84:
            raise ValueError("Falta la cabecera del STL binario.")
        facetas = struct.unpack_from("<I", cabecera, 80)[0]
        if stl.stat().st_size != 84 + FACETA_STL.size * facetas:
            raise ValueError("El tamaño del STL binario no coincide con su número de facetas.")
        area_total = math.fsum(map(area_faceta, leer_facetas(entrada)))
        if not math.isfinite(area_total) or area_total <= 0:
            raise ValueError("El STL debe tener área superficial finita y positiva.")

        paso = area_total / cantidad
        acumulada = 0.0
        puntos = []
        for faceta in leer_facetas(entrada):
            acumulada += area_faceta(faceta)
            while len(puntos) < cantidad and (len(puntos) + 0.5) * paso <= acumulada:
                u, v = aleatorio.random(), aleatorio.random()
                if u + v > 1:
                    u, v = 1 - u, 1 - v
                a, b, c = faceta
                punto = tuple(a[i] + u * (b[i] - a[i]) + v * (c[i] - a[i]) for i in range(3))
                puntos.append(punto)
            if len(puntos) == cantidad:
                return puntos
    raise ValueError("El área acumulada del STL no alcanzó todos los puntos solicitados.")


def guardar_puntos(puntos, destino):
    with destino.open("w", encoding="utf-8", newline="") as salida:
        tabla = csv.writer(salida)
        tabla.writerow(("X", "Y", "Z", "ID", "Label", "Parts to map"))
        for numero, punto in enumerate(puntos, 1):
            xyz = (format(coordenada, ".12g") for coordenada in punto)
            tabla.writerow((*xyz, numero, f"AETHER_{numero:06d}", 1))


def leer_resultados(origen):
    with origen.open(encoding="utf-8-sig", newline="") as entrada:
        tabla = csv.reader(entrada, skipinitialspace=True)
        unidades = next(tabla, [])
        columnas = [texto.strip() for texto in next(tabla, [])]
        requeridas = ("Name", "X", "Y", "Z", "Von Mises", "Coordinate System Name")
        if any(columnas.count(nombre) != 1 for nombre in requeridas):
            raise ValueError("Se requiere el CSV de sondas de SimSolid con sus dos cabeceras originales.")
        nombre, x, y, z, tension, marco = [columnas.index(campo) for campo in requeridas]
        if not ({"Coordinates [mm]", "Stresses [MPa]"} <= set(unidades)):
            raise ValueError("Exporte coordenadas en mm y tensiones en MPa desde SimSolid.")

        resultados = []
        for fila in tabla:
            if not any(celda.strip() for celda in fila):
                continue
            numero = tabla.line_num
            if len(fila) != len(columnas):
                raise ValueError(f"Número inesperado de columnas en la fila {numero}.")
            if fila[marco].strip() != "Global coordinate system":
                raise ValueError(f"Seleccione el sistema de coordenadas global en la fila {numero}.")
            try:
                xyz = tuple(float(fila[i]) for i in (x, y, z))
                valor = float(fila[tension])
            except ValueError as error:
                raise ValueError(f"Lectura inválida en la fila {numero}.") from error
            if not all(map(math.isfinite, (*xyz, valor))) or valor < 0:
                raise ValueError(f"Lectura de von Mises o coordenadas fuera de dominio en la fila {numero}.")
            resultados.append((numero, fila[nombre], xyz, valor))

    if not resultados:
        raise ValueError("El CSV no contiene resultados.")
    return resultados


def guardar_vtu(resultados, destino):
    """Escribe una celda VTK_VERTEX por lectura, incluidas las que coinciden en XYZ."""
    cantidad = len(resultados)
    raiz = xml.Element("VTKFile", type="UnstructuredGrid", version="0.1", byte_order="LittleEndian")
    malla = xml.SubElement(raiz, "UnstructuredGrid")
    pieza = xml.SubElement(malla, "Piece", NumberOfPoints=str(cantidad), NumberOfCells=str(cantidad))

    def arreglo(padre, nombre, tipo, valores, **atributos):
        datos = xml.SubElement(padre, "DataArray", Name=nombre, type=tipo, format="ascii", **atributos)
        datos.text = " ".join(map(str, valores))

    escala = "Von_Mises_MPa"
    campos = xml.SubElement(pieza, "PointData", Scalars=escala)
    arreglo(campos, escala, "Float64", (r[3] for r in resultados))
    arreglo(campos, "Fila_CSV", "Int64", (r[0] for r in resultados))
    puntos = xml.SubElement(pieza, "Points")
    arreglo(puntos, "XYZ_mm", "Float64", (v for r in resultados for v in r[2]), NumberOfComponents="3")
    celdas = xml.SubElement(pieza, "Cells")
    arreglo(celdas, "connectivity", "Int64", range(cantidad))
    arreglo(celdas, "offsets", "Int64", range(1, cantidad + 1))
    arreglo(celdas, "types", "UInt8", (1 for _ in resultados))
    xml.indent(raiz, space="  ")
    xml.ElementTree(raiz).write(destino, encoding="utf-8", xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    tareas = parser.add_subparsers(dest="tarea", required=True)
    preparar = tareas.add_parser("preparar", help="Escribe el CSV de puntos para SimSolid.")
    preparar.add_argument("stl", type=Path, help="STL binario nominal del estudio, en mm.")
    preparar.add_argument("salida", type=Path, help="Archivo CSV de puntos de consulta.")
    preparar.add_argument("--muestras", type=int, default=5000)
    convertir = tareas.add_parser("convertir", help="Escribe el VTU para FreeCAD FEM.")
    convertir.add_argument("csv", type=Path, help="CSV de resultados exportado por SimSolid.")
    convertir.add_argument("salida", type=Path, help="Archivo VTU de resultados en puntos.")
    args = parser.parse_args()

    try:
        if args.tarea == "preparar":
            if args.muestras < 1 or args.salida.suffix.lower() != ".csv":
                parser.error("Indique una cantidad positiva y una salida .csv.")
            if args.stl.resolve() == args.salida.resolve():
                parser.error("Use archivos distintos para la geometría y los puntos.")
            puntos = preparar_puntos(args.stl, args.muestras)
            guardar_puntos(puntos, args.salida)
            print(f"{len(puntos)} puntos nominales en mm: {args.salida}")
        else:
            if args.salida.suffix.lower() != ".vtu" or args.csv.resolve() == args.salida.resolve():
                parser.error("Indique un archivo .vtu distinto del CSV de resultados.")
            resultados = leer_resultados(args.csv)
            guardar_vtu(resultados, args.salida)
            maximo = max(resultados, key=lambda r: r[3])
            print(f"{len(resultados)} lecturas. Máximo puntual: {maximo[3]:g} MPa ({maximo[1]}).")
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
