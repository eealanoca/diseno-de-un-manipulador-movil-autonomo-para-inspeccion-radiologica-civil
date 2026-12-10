"""Asocia las rutas registradas antes y después de una decisión del supervisor."""

import json


MOTIVOS_RETIRADA = {
    "interferencia_sin_paso": "Cierre transversal · retorno",
    "reserva_insuficiente": "Presupuesto gamma · retorno",
}


def cambios_registrados(control):
    """Recupera ambas rutas de los acuses M20, en sus respectivos sellos."""
    eventos = []
    anterior = None
    confirmacion = False
    for fila in control.values():
        ruta = json.loads(fila.get("trayectoria_m20") or "[]")
        celdas = int(fila["celdas_lidar_m20"])
        motivo = fila["motivo"]
        if ruta and anterior is not None:
            cierre = fila["modo"] == "retorno" and motivo in MOTIVOS_RETIRADA
            cambio_modo = anterior["modo"] != fila["modo"]
            primera_confirmacion = celdas > 0 and not confirmacion
            if primera_confirmacion or (cierre and cambio_modo):
                titulo = MOTIVOS_RETIRADA[motivo] if cierre else "Ocupación LiDAR · nueva ruta"
                eventos.append(dict(
                    t_anterior_s=float(anterior["t_s"]), t_s=float(fila["t_s"]),
                    etiqueta=titulo, celdas=celdas,
                    ruta_anterior=json.loads(anterior["trayectoria_m20"]), ruta_elegida=ruta,
                ))
                confirmacion |= primera_confirmacion
        if ruta:
            anterior = fila
    return eventos


def evento_visible(eventos, tiempo, duracion_s=8.):
    return next((ev for ev in reversed(eventos) if 0. <= tiempo - ev["t_s"] <= duracion_s), None)
