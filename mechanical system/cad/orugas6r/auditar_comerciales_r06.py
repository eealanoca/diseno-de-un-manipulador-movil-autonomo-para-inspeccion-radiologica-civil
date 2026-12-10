"""Comprueba las referencias comerciales en el archivo nativo de R06."""

import argparse
import csv
from hashlib import file_digest
import json
from pathlib import Path

from conjunto import app, guardar_json
from cad.orugas6r.frenos_oruga_r06 import ARCHIVO_FRENO, ARCHIVO_PERNO, PERNOS_OEM_FRENO, PLACAS_OEM_FRENO


REFERENCIAS = [
    ("Orugas", "CubeMars AK70-10 KV100 V2", "ak70-10.step", ("OEMTraccionI", "OEMTraccionD")),
    ("Pedestal J1", "CubeMars AK70-10 KV100 V2", "ak70-10.step", ("OEMPedestal",)),
    ("Hombro J2 y codo J3", "CubeMars AK80-64 KV80", "ak80-64.step", ("AB2OEM", "AB3OEM")),
    ("Rollo J4 e inclinación J5", "CubeMars AK45-10 KV75", "ak45-10.step", ("OEMJ4", "OEMJ5")),
    ("Brida J6", "CubeMars AK40-10 KV170", "ak40-10.step", ("OEMJ6",)),
    ("Motorreductor de pinza", "Pololu 5703", "pololu-5703.step", ("PI03",)),
    ("Frenos de tracción", "Kendrion INTORQ BFK458-06N 24 V, Ø10 H7", ARCHIVO_FRENO, PLACAS_OEM_FRENO),
    ("Fijación de los soportes de freno", "DamenCNC 2798 M6 × 30, ISO 7380-1", ARCHIVO_PERNO, PERNOS_OEM_FRENO),
    ("LiDAR", "Hokuyo UST-10LX", "hokuyo-ust-10lx.step", ("EQ10",)),
    ("Cámara", "Luxonis OAK-D Lite DM9095", "oak-d-lite-enclosure.step", ("EQ111",)),
]


def huella(ruta):
    with ruta.open("rb") as archivo:
        return file_digest(archivo, "sha256").hexdigest()


def auditar(salida, proveedores):
    ruta = salida / "AETHER-R06.FCStd"
    manifest = json.loads((salida / "procedencia_oem.json").read_text(encoding="utf-8"))
    manifest = {registro["archivo"]: registro for registro in manifest}
    cad = app.openDocument(str(ruta))
    filas = []
    try:
        for sistema, modelo, archivo, ids in REFERENCIAS:
            registro = manifest[archivo]
            if huella(proveedores / archivo) != registro["sha256"]:
                raise ValueError(f"No coincide la huella del archivo de proveedor {archivo}.")
            for codigo in ids:
                objeto = cad.getObject(codigo)
                if objeto is None or objeto.Shape.isNull():
                    raise ValueError(f"Falta la geometría comercial {codigo} en el ensamblaje.")
            filas.append(dict(sistema=sistema, referencia=modelo, objetos=" ".join(ids), archivo=archivo,
                              fuente=registro["proveedor"], sha256=registro["sha256"], estado="CAD integrado"))
        for sistema, referencia, ids, estado in (
            ("Liberación del pestillo", "Kendrion H1686-R-F-24V DC 100 ED", "PS06 PS09", "Geometría por ficha, STEP pendiente"),
            ("Frenos del brazo", "Diseño R05", "AF* FA*", "Diseño propio con sustitución comercial pendiente"),
            ("Rodamientos de hombro y codo", "SKF 6005-2Z", "AR06 AB3CE", "Geometría por cotas de catálogo"),
            ("Energía, control, comunicaciones e instrumentación", "Reservas de diseño", "EQ01 EQ02 EQ03 EQ04 EQ05 EQ06 EQ07 EQ08 EQ09 EQ13 EQ14",
             "Selección y CAD de proveedor pendientes"),
        ):
            filas.append(dict(sistema=sistema, referencia=referencia, objetos=ids, archivo="", fuente="",
                              sha256="", estado=estado))
    finally:
        app.closeDocument(cad.Name)
    guardar_json(salida / "auditoria_comercial_r06.json", dict(sha256_cad=huella(ruta), componentes=filas))
    with (salida / "auditoria_comercial_r06.csv").open("w", newline="", encoding="utf-8") as archivo:
        tabla = csv.DictWriter(archivo, fieldnames=list(filas[0]))
        tabla.writeheader()
        tabla.writerows(filas)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida", type=Path)
    parser.add_argument("proveedores", type=Path)
    opciones = parser.parse_args()
    auditar(opciones.salida.resolve(), opciones.proveedores.resolve())
