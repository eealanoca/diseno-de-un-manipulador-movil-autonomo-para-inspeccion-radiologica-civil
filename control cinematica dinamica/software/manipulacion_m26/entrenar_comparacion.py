"""Entrena DQN y Double DQN con presupuestos y particiones comunes."""

from argparse import ArgumentParser
import hashlib
import json
from pathlib import Path
import resource
from time import perf_counter

import numpy as np

from entorno_dqn import BancoCartesiano, LIMITE_PASOS
from entrenar_dqn import (
    ANCHO_OCULTO, CALENTAMIENTO, DESCUENTO, LOTE, PERIODO_GRADIENTE, PERIODO_OBJETIVO,
    SEMILLA_TEST, SEMILLA_VAL, TAM_MEMORIA, TASA, DobleDQN, Memoria, evaluar,
    guardar_csv, resultado, resumir,
)
from politica_dqn import ACCIONES, N_ENTRADAS, PARAMETROS, propagar


METODOS = ("dqn", "doble_dqn")
SEMILLAS = (13, 29, 47, 61, 79)
EPSILON_MINIMO = .06
FRACCION_DECAIMIENTO = .75
INICIO_AJUSTE = 1_000_000
AMPLITUD_BLOQUE = 1_000_000_000


def epsilon(pasos, presupuesto):
    return max(EPSILON_MINIMO, 1. - pasos / (FRACCION_DECAIMIENTO * presupuesto))


def elegir(red, estado, mascara, exploracion, azar):
    # Se consumen dos extracciones por paso en las dos variantes, incluso al explotar.
    probabilidad, indice = azar.random(2)
    if probabilidad < exploracion:
        opciones = np.flatnonzero(mascara)
        return int(opciones[int(indice * opciones.size)])
    valores = propagar(estado, red.pesos)[-1]
    return int(np.argmax(np.where(mascara, valores, -np.inf)))


def instantanea(destino, metodo, semilla, pasos, red, n_validacion):
    relativa = Path("pesos") / metodo / f"semilla_{semilla}" / f"pasos_{pasos:06d}.npz"
    archivo = destino / relativa
    archivo.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(archivo, **dict(zip(PARAMETROS, red.pesos, strict=True)))
    huella = hashlib.sha256(archivo.read_bytes()).hexdigest()
    validacion = resumir(evaluar(red.pesos, SEMILLA_VAL, n_validacion, "ajuste"))
    inferior, superior = validacion.pop("ic95_wilson")
    validacion.pop("exitos_por_fase")
    return {
        "metodo": metodo, "semilla_red": semilla, "pasos_ambientales": pasos,
        "actualizaciones": red.ajustes, **validacion, "ic95_inferior": inferior,
        "ic95_superior": superior, "pesos": relativa.as_posix(), "sha256": huella,
    }


def entrenar(destino, metodo, semilla, puntos, n_validacion):
    red, memoria = DobleDQN(semilla, doble=metodo == "doble_dqn"), Memoria()
    azar = np.random.default_rng(np.random.SeedSequence((semilla, 1)))
    presupuesto, puntos = puntos[-1], set(puntos)
    validaciones = [instantanea(destino, metodo, semilla, 0, red, n_validacion)]
    historia, episodio = [], 0
    while memoria.escrituras < presupuesto:
        inicio = memoria.escrituras
        exploracion = epsilon(inicio, presupuesto)
        semilla_tarea = INICIO_AJUSTE + AMPLITUD_BLOQUE * semilla + episodio
        tarea = BancoCartesiano(semilla_tarea, "ajuste")
        estado, mascara = tarea.observar()
        perdidas = []
        episodio += 1
        while memoria.escrituras < presupuesto and not tarea.finalizado and mascara.any():
            exploracion = epsilon(memoria.escrituras, presupuesto)
            accion = elegir(red, estado, mascara, exploracion, azar)
            recompensa = tarea.paso(accion)
            siguiente, mascara = tarea.observar()
            memoria.registrar(estado, accion, recompensa, siguiente, tarea.finalizado)
            pasos = memoria.escrituras
            if pasos >= CALENTAMIENTO and pasos % PERIODO_GRADIENTE == 0:
                perdidas.append(red.actualizar(memoria))
            if pasos in puntos:
                registro = instantanea(destino, metodo, semilla, pasos, red, n_validacion)
                validaciones.append(registro)
                print(f"{metodo}, semilla {semilla}, paso {pasos}: "
                      f"{registro['exitos']}/{n_validacion} éxitos en validación", flush=True)
            estado = siguiente
        if tarea.finalizado or not mascara.any():
            historia.append({
                "metodo": metodo, "semilla_red": semilla, "episodio": episodio,
                "pasos_ambientales_inicio": inicio, "pasos_ambientales": memoria.escrituras,
                "actualizaciones": red.ajustes, "epsilon_inicio": epsilon(inicio, presupuesto),
                "epsilon_fin": exploracion, "perdida_huber": float(np.mean(perdidas)) if perdidas else "",
                **vars(resultado(semilla_tarea, tarea)),
            })

    def criterio(registro):
        pasos_exito = registro["pasos_exito_media"]
        return (
            registro["exitos"],
            -pasos_exito if pasos_exito is not None else -LIMITE_PASOS,
            -registro["pasos_ambientales"],
        )

    elegido = max(validaciones[1:], key=criterio)
    for registro in validaciones:
        registro["elegido"] = registro is elegido
    pasos_completos = historia[-1]["pasos_ambientales"] if historia else 0
    modelo = {
        "metodo": metodo, "semilla_red": semilla, "pasos_registro": elegido["pasos_ambientales"],
        "pesos": elegido["pesos"], "sha256": elegido["sha256"],
        "pasos_ambientales": presupuesto, "actualizaciones": red.ajustes,
        "episodios_completos": len(historia), "episodios_iniciados": episodio,
        "transiciones_episodio_parcial": presupuesto - pasos_completos,
        "criterio_validacion": {
            "exitos": elegido["exitos"], "episodios": elegido["episodios"],
            "pasos_exito_media": elegido["pasos_exito_media"],
        },
    }
    return modelo, historia, validaciones


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("destino", type=Path)
    cli.add_argument("--pasos", type=int, default=50_000)
    cli.add_argument("--intervalo", type=int, default=10_000)
    cli.add_argument("--semillas", nargs="+", type=int, default=SEMILLAS)
    cli.add_argument("--validacion", type=int, default=40)
    args = cli.parse_args()
    if not CALENTAMIENTO <= args.pasos < AMPLITUD_BLOQUE or not 0 < args.intervalo <= args.pasos:
        cli.error("El presupuesto debe cubrir el calentamiento y el intervalo debe caber en el presupuesto.")
    if not 1 <= args.validacion <= SEMILLA_TEST - SEMILLA_VAL:
        cli.error("Las semillas de validación deben quedar fuera del contraste reservado.")
    if len(set(args.semillas)) != len(args.semillas) or any(s < 0 for s in args.semillas):
        cli.error("Especifique semillas diferentes y no negativas.")

    args.destino.mkdir(parents=True)
    t0 = perf_counter()
    puntos = (0, *range(args.intervalo, args.pasos, args.intervalo), args.pasos)
    modelos, historia, validaciones = [], [], []
    for semilla in args.semillas:
        for metodo in METODOS:
            modelo, episodios, instantaneas = entrenar(args.destino, metodo, semilla, puntos, args.validacion)
            modelos.append(modelo)
            historia.extend(episodios)
            validaciones.extend(instantaneas)
    guardar_csv(args.destino / "entrenamiento.csv", historia)
    guardar_csv(args.destino / "validacion.csv", validaciones)
    regla = resumir(evaluar(None, SEMILLA_VAL, args.validacion, "ajuste"))
    protocolo = {
        "arquitectura": [N_ENTRADAS, ANCHO_OCULTO, ANCHO_OCULTO, len(ACCIONES)], "numpy": np.__version__,
        "descuento": DESCUENTO, "tasa_adam": TASA, "lote": LOTE, "transiciones_memoria": TAM_MEMORIA,
        "calentamiento": CALENTAMIENTO, "pasos_por_gradiente": PERIODO_GRADIENTE,
        "periodo_objetivo_en_gradientes": PERIODO_OBJETIVO, "epsilon_minimo": EPSILON_MINIMO,
        "fraccion_decaimiento_lineal_epsilon": FRACCION_DECAIMIENTO,
        "semillas_entrenamiento": list(args.semillas), "semillas_validacion": [SEMILLA_VAL, SEMILLA_VAL + args.validacion - 1],
        "semillas_prueba_original_reservada": [SEMILLA_TEST, SEMILLA_TEST + 119],
        "origen_semilla_escenas_ajuste": INICIO_AJUSTE, "amplitud_bloque_semillas_ajuste": AMPLITUD_BLOQUE,
        "regla_semilla_escenas_ajuste": "origen + amplitud_bloque * semilla_red + índice de episodio desde cero",
        "regla_semilla_exploracion": "SeedSequence((semilla_red, 1)); dos extracciones por transición",
        "regla_semilla_inicializacion_y_repeticion": "default_rng(semilla_red); tras inicializar continúa para repetición",
        "presupuesto_pasos_por_modelo": args.pasos, "pasos_instantaneas": list(puntos),
        "seleccion": "Máximo de éxitos; a igualdad, menor media de pasos de los éxitos y primer punto.",
        "regla_validacion": regla, "modelos": modelos,
        "pared_s": perf_counter() - t0, "pico_rss_kib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
    }
    (args.destino / "protocolo_entrenamiento.json").write_text(
        json.dumps(protocolo, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8",
    )
    print(f"Entrenamiento completado en {protocolo['pared_s']:.2f} s, "
          f"pico de {protocolo['pico_rss_kib']} KiB", flush=True)


if __name__ == "__main__":
    main()
