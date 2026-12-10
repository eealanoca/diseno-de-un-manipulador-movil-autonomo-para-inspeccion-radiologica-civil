"""Repite los casos fallidos del contraste con los pesos exportados."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np

from entrenar_dqn import convencional
from entorno_dqn import BancoCartesiano
from politica_dqn import ACCIONES, PoliticaDQN


def reproducir(semilla, elegir):
    banco = BancoCartesiano(semilla, "contraste")
    visitadas, acciones = Counter(), []
    while not banco.finalizado:
        _, mascara = banco.observar()
        if not mascara.any():
            break
        accion = elegir(banco, mascara)
        if banco.fase == 3:
            visitadas[tuple(np.round(banco.posicion, 9))] += 1
            acciones.append(ACCIONES[accion])
        banco.paso(accion)
    return dict(fase_final=banco.fase, pasos=banco.pasos,
                visitas_repetidas=sum(visitadas.values()) - len(visitadas),
                ultimas_direcciones_traslado=acciones[-10:])


def verificar(estudio):
    metricas = json.loads((estudio / "metricas_dqn_m26.json").read_text(encoding="utf-8"))
    elegida = str(metricas["semilla_elegida_validacion"])
    with (estudio / "ensayos_dqn_m26.csv").open(encoding="utf-8", newline="") as archivo:
        episodios = {(f["metodo"], int(f["semilla"])): f for f in csv.DictReader(archivo)
                     if f["metodo"] == "convencional" or f["semilla_red"] == elegida}
    politica = PoliticaDQN(estudio / "pesos_dqn_m26.npz")
    metodos = {
        "doble_dqn": lambda banco, m: politica.elegir(banco.error, banco.fase, m)[0],
        "convencional": lambda banco, m: convencional(banco.error, m),
    }
    fallos = sorted({s for (_, s), fila in episodios.items() if fila["exito"] == "False"})
    diagnostico = {}
    for semilla in fallos:
        resultados = {}
        for metodo, elegir in metodos.items():
            registro = episodios[metodo, semilla]
            caso = reproducir(semilla, elegir)
            if any(caso[k] != int(registro[k]) for k in ("fase_final", "pasos")):
                raise ValueError(f"La reproducción del caso {semilla} difiere para {metodo}.")
            resultados[metodo] = caso
        diagnostico[str(semilla)] = resultados
    return diagnostico


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("estudio", type=Path)
    estudio = cli.parse_args().estudio
    texto = json.dumps(verificar(estudio), ensure_ascii=False, indent=2) + "\n"
    (estudio / "diagnostico_fallos_dqn_m26.json").write_text(texto, encoding="utf-8")
    print(texto, end="")
