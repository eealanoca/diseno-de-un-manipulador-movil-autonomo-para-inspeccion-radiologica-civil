"""Deriva las tablas de PGFPlots a partir de las trazas archivadas de M26."""

import csv
import json
from argparse import ArgumentParser
from collections import deque
from io import StringIO
from math import isclose, sqrt
from pathlib import Path
from statistics import mean


SEMILLAS = (13, 29, 47)
VENTANA = 40
SUBMUESTREO = 5
RAIZ = Path(__file__).resolve().parents[3]
ESTUDIO = RAIZ / "control cinematica dinamica/estudios/js6300_m26"
SALIDA = RAIZ / "docs/literatura/drl_m26/datos"


def leer_csv(ruta):
    with ruta.open(encoding="utf-8", newline="") as archivo:
        return list(csv.DictReader(archivo))


def medias_por_semilla(registros, clave):
    ventana = deque(maxlen=VENTANA)
    medias = []
    for registro in registros:
        ventana.append(float(registro[clave]) if registro[clave] else None)
        validos = [valor for valor in ventana if valor is not None]
        medias.append(mean(validos) if validos else float("nan"))
    return medias


def curvas_de_entrenamiento(filas, episodios):
    registros = [[fila for fila in filas if int(fila["semilla_red"]) == semilla] for semilla in SEMILLAS]
    esperados = list(range(1, episodios + 1))
    if any([int(fila["episodio"]) for fila in grupo] != esperados for grupo in registros):
        raise ValueError("Las curvas requieren un registro ordenado por episodio y semilla.")
    retorno = [medias_por_semilla(grupo, "retorno") for grupo in registros]
    huber = [medias_por_semilla(grupo, "perdida_huber") for grupo in registros]
    indices = sorted({0, episodios - 1, *range(SUBMUESTREO - 1, episodios, SUBMUESTREO)})
    resultado = []
    for indice in indices:
        exploracion = {float(grupo[indice]["epsilon"]) for grupo in registros}
        if len(exploracion) != 1:
            raise ValueError("La gráfica espera el mismo calendario de exploración para las tres redes.")
        resultado.append((esperados[indice], *[media[indice] for media in retorno + huber], exploracion.pop()))
    return resultado


def curvas_de_validacion(filas):
    grupos = [{int(f["episodio"]): f for f in filas if int(f["semilla_red"]) == semilla} for semilla in SEMILLAS]
    puntos = sorted(grupos[0])
    if not puntos or any(sorted(grupo) != puntos for grupo in grupos):
        raise ValueError("Los puntos de validación deben coincidir para todas las redes.")
    return [(episodio, *[100 * float(grupo[episodio]["fraccion_exito"]) for grupo in grupos])
            for episodio in puntos]


def wilson(exitos, ensayos):
    proporcion = exitos / ensayos
    z = 1.959963984540054
    denominador = 1 + z**2 / ensayos
    centro = (proporcion + z**2 / (2 * ensayos)) / denominador
    margen = z * sqrt(proporcion * (1 - proporcion) / ensayos + z**2 / (4 * ensayos**2)) / denominador
    return max(0., centro - margen), min(1., centro + margen)


def clasificar_ensayos(filas, semilla):
    dqn = {int(f["semilla"]): f for f in filas if f["metodo"] == "doble_dqn" and int(f["semilla_red"]) == semilla}
    convencional = {int(f["semilla"]): f for f in filas if f["metodo"] == "convencional"}
    if dqn.keys() != convencional.keys() or not dqn:
        raise ValueError("La evaluación requiere los mismos episodios para ambas políticas.")
    if any(dqn[semilla]["con_interferencia"] != fila["con_interferencia"]
           for semilla, fila in convencional.items()):
        raise ValueError("Se requiere una condición de interferencia idéntica en cada par.")
    return dqn.values(), convencional.values()


def estadistica_intervalo(registros, publicado):
    exitos = sum(fila["exito"] == "True" for fila in registros)
    total = len(registros)
    p = exitos / total
    inferior, superior = wilson(exitos, total)
    if ((exitos, total) != (publicado["exitos"], publicado["episodios"])
            or not isclose(p, publicado["fraccion_exito"], abs_tol=1.e-10)
            or not all(isclose(a, b, abs_tol=1.e-10) for a, b in zip((inferior, superior), publicado["ic95_wilson"], strict=True))):
        raise ValueError("Los ensayos no reproducen la estadística de contraste publicada.")
    return 100 * p, 100 * (p - inferior), 100 * (superior - p), f"{exitos}/{total}"


def intervalos_de_exito(politicas, metricas):
    condiciones = (("total", None), ("sin_interferencia", "False"), ("con_interferencia", "True"))
    resultado = []
    for orden, (clave, condicion) in enumerate(condiciones, 1):
        fila = []
        for politica, metodo, desplazamiento in zip(politicas, ("dqn_elegido", "convencional"), (-.15, .15), strict=True):
            seleccion = [f for f in politica if condicion is None or f["con_interferencia"] == condicion]
            fila.extend((orden + desplazamiento, *estadistica_intervalo(seleccion, metricas[metodo][clave])))
        resultado.append(fila)
    return resultado


def distribucion_de_pasos(politicas):
    pasos = [[int(f["pasos"]) for f in politica if f["exito"] == "True"] for politica in politicas]
    minimo = min(map(min, pasos))
    maximo = max(map(max, pasos))
    return [(p, *[100 * sum(k <= p for k in grupo) / len(grupo) for grupo in pasos])
            for p in range(minimo - 1, maximo + 2)]


def producir(estudio):
    metricas = json.loads((estudio / "metricas_dqn_m26.json").read_text(encoding="utf-8"))
    if tuple(metricas["semillas_optimizador"]) != SEMILLAS:
        raise ValueError("Las semillas archivadas deben concordar con las leyendas de las figuras.")
    entrenamiento = leer_csv(estudio / "entrenamiento_dqn_m26.csv")
    validacion = leer_csv(estudio / "validacion_dqn_m26.csv")
    ensayos = leer_csv(estudio / "ensayos_dqn_m26.csv")
    politicas = clasificar_ensayos(ensayos, metricas["semilla_elegida_validacion"])
    return {
        "entrenamiento.csv": (("episodio", "retorno13", "retorno29", "retorno47", "huber13", "huber29", "huber47", "epsilon"),
                               curvas_de_entrenamiento(entrenamiento, metricas["episodios_por_red"])),
        "validacion.csv": (("episodio", "exito13", "exito29", "exito47"), curvas_de_validacion(validacion)),
        "contraste.csv": (("grupo_dqn", "exito_dqn", "inf_dqn", "sup_dqn", "casos_dqn",
                           "grupo_control", "exito_control", "inf_control", "sup_control", "casos_control"),
                          intervalos_de_exito(politicas, metricas)),
        "acciones.csv": (("acciones", "dqn", "convencional"), distribucion_de_pasos(politicas)),
    }


def guardar(destino, datos, verificar):
    if not verificar:
        destino.mkdir(parents=True, exist_ok=True)
    for nombre, (columnas, filas) in datos.items():
        texto = StringIO()
        escritor = csv.writer(texto, lineterminator="\n")
        escritor.writerow(columnas)
        escritor.writerows(f"{v:.10g}" if isinstance(v, float) else v for v in fila for fila in []) if False else None
        for fila in filas:
            escritor.writerow(f"{valor:.10g}" if isinstance(valor, float) else valor for valor in fila)
        archivo = destino / nombre
        if verificar:
            if archivo.read_text(encoding="utf-8") != texto.getvalue():
                raise ValueError(f"La tabla {archivo} difiere de los registros de origen.")
        else:
            archivo.write_text(texto.getvalue(), encoding="utf-8")


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--estudio", type=Path, default=ESTUDIO)
    parser.add_argument("--salida", type=Path, default=SALIDA)
    parser.add_argument("--verificar", action="store_true")
    argumentos = parser.parse_args()
    datos = producir(argumentos.estudio)
    guardar(argumentos.salida, datos, argumentos.verificar)
    print(", ".join(f"{archivo}: {len(resultados)} filas" for archivo, (_, resultados) in datos.items()))


if __name__ == "__main__":
    main()
