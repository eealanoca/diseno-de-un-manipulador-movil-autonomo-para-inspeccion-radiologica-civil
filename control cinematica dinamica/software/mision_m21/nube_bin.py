"""Formato compacto XYZ del registrador PointCloud2 de AETHER."""

import struct


CABECERA = struct.Struct("<qII")


def leer_paquetes(archivo, columnas, capas):
    with archivo.open("rb") as entrada:
        while bloque := entrada.read(CABECERA.size):
            if len(bloque) != CABECERA.size:
                raise ValueError(f"Cabecera incompleta en {archivo}")
            sello, ancho, alto = CABECERA.unpack(bloque)
            if (ancho, alto) != (columnas, capas):
                raise ValueError(f"Tamaño de PointCloud2 inesperado: {ancho} × {alto}")
            longitud = ancho * alto * 12
            datos = entrada.read(longitud)
            if len(datos) != longitud:
                raise ValueError(f"Retornos incompletos en {archivo}")
            yield sello, datos
