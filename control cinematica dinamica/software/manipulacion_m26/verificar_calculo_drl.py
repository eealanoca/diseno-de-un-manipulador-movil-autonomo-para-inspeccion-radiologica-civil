"""Coteja los ejemplos matemáticos de Double DQN con el banco y sus registros."""

import argparse
from copy import deepcopy
import csv
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from entorno_dqn import BancoCartesiano, SEPARACION_M
from entrenar_comparacion import AMPLITUD_BLOQUE, INICIO_AJUSTE, elegir, epsilon
from entrenar_dqn import (
    CALENTAMIENTO, DESCUENTO, LOTE, PERIODO_GRADIENTE, DobleDQN, Memoria,
    valores_continuacion, wilson,
)
from politica_dqn import ACCIONES, PoliticaDQN, propagar


SEMILLA = 47


def cotejar_ajuste(presupuesto):
    red, memoria = DobleDQN(SEMILLA), Memoria()
    azar = np.random.default_rng(np.random.SeedSequence((SEMILLA, 1)))
    indices = np.arange(LOTE)
    fila = 26
    episodio = 0
    while memoria.escrituras < 520:
        banco = BancoCartesiano(INICIO_AJUSTE + AMPLITUD_BLOQUE * SEMILLA + episodio, "ajuste")
        episodio += 1
        estado, mascara = banco.observar()
        while memoria.escrituras < 520 and not banco.finalizado and mascara.any():
            accion = elegir(red, estado, mascara, epsilon(memoria.escrituras, presupuesto), azar)
            recompensa = banco.paso(accion)
            siguiente, mascara = banco.observar()
            memoria.registrar(estado, accion, recompensa, siguiente, banco.finalizado)
            estado = siguiente
            paso = memoria.escrituras
            if paso < CALENTAMIENTO or paso % PERIODO_GRADIENTE:
                continue

            s, a, r, sn, terminal = memoria.lote(deepcopy(red.rng))
            mn = sn[:, -len(ACCIONES):].astype(bool)
            q = propagar(s, red.pesos)[-1][indices, a]
            activa = propagar(sn, red.pesos)[-1]
            objetivo = propagar(sn, red.objetivo)[-1]
            y = r + DESCUENTO * valores_continuacion(objetivo, mn, terminal, activa)
            error = q - y
            perdida = np.where(abs(error) < 1, error**2 / 2, abs(error) - .5)
            g = np.clip(error, -1, 1) / LOTE
            media = red.actualizar(memoria)
            np.testing.assert_allclose(media, np.mean(perdida), atol=1e-7)
            if paso == 512:
                np.testing.assert_allclose(
                    [media, g[a == 0].sum(), red.pesos[-1][0]],
                    [.547684, -.02792721, .000800], atol=1e-6,
                )
            if paso == 520:
                assert red.ajustes == 3 and a[fila] == 2 and not terminal[fila]
                assert tuple(mn[fila]) == (1, 1, 1, 1, 0, 1)
                assert np.argmax(np.where(mn[fila], objetivo[fila], -np.inf)) == 0
                assert np.argmax(np.where(mn[fila], activa[fila], -np.inf)) == 1
                clasico = r + DESCUENTO * valores_continuacion(objetivo, mn, terminal)
                np.testing.assert_allclose(
                    [clasico[fila], y[fila], error[fila], perdida[fila], g[fila], media],
                    [-.411609, -.439414, .110472, .006102, .001151, .657663],
                    atol=2e-6,
                )


def cotejar_prueba(estudio, modelo):
    archivo = estudio / modelo["pesos"]
    assert sha256(archivo.read_bytes()).hexdigest() == modelo["sha256"]
    red = PoliticaDQN(archivo)
    with (estudio / "comparacion_decisiones.csv").open(encoding="utf-8", newline="") as stream:
        registros = [r for r in csv.DictReader(stream)
                     if r["metodo"] == "doble_dqn" and r["semilla_red"] == str(SEMILLA)]
    traza = [r for r in registros if r["semilla_caso"] == "200000"]
    tarea = BancoCartesiano(200000, "contraste")
    recompensas = []
    for registro in traza:
        mascara = tarea.compuerta()[0]
        accion, q = red.elegir(tarea.error, tarea.fase, mascara)
        assert registro["accion"] == ACCIONES[accion]
        np.testing.assert_allclose(q[accion], float(registro["q_elegido"]), atol=2e-6)
        recompensas.append(tarea.paso(accion))
    assert tarea.finalizado and len(traza) == 56
    retorno = 0.
    for registro, recompensa in zip(reversed(traza), reversed(recompensas), strict=True):
        retorno = recompensa + DESCUENTO * retorno
        np.testing.assert_allclose([recompensa, retorno], [
            float(registro["recompensa"]), float(registro["retorno_descontado_restante"]),
        ], atol=1e-12)
    d = np.array([float(r["error_q"]) for r in registros])
    assert len(d) == 6746 and (d > 0).sum() == 1140
    np.testing.assert_allclose([d.sum(), abs(d).sum(), d @ d],
                               [-14168.95, 19225.41, 113382.69], atol=.005, rtol=0.)
    traslado = min((r for r in registros if r["fase"] == "trasladar"
                    and r["distancia_segmento_obstaculo_m"]),
                   key=lambda r: float(r["distancia_segmento_obstaculo_m"]))
    caja = BancoCartesiano(int(traslado["semilla_caso"]), "contraste").caja
    assert traslado["semilla_caso"] == "200017" and traslado["paso"] == "27"
    holgura_y = caja[0][1] + SEPARACION_M - float(traslado["inicio_y_m"])
    np.testing.assert_allclose(holgura_y, float(traslado["distancia_segmento_obstaculo_m"]), atol=1e-12)
    np.testing.assert_allclose(wilson(118, 120), [.9413, .9954], atol=5e-5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("estudio", type=Path, help="Directorio comparacion_dqn")
    estudio = parser.parse_args().estudio
    protocolo = json.loads((estudio / "protocolo_entrenamiento.json").read_text(encoding="utf-8"))
    modelo = next(m for m in protocolo["modelos"]
                  if m["metodo"] == "doble_dqn" and m["semilla_red"] == SEMILLA)
    cotejar_ajuste(modelo["pasos_ambientales"])
    cotejar_prueba(estudio, modelo)
    print("Lotes 1 y 3, episodio 200000, holgura 200017 y errores Q cotejados.")


if __name__ == "__main__":
    main()
