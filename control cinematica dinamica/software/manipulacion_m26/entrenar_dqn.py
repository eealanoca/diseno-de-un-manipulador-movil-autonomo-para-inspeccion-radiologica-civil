"""Entrena y contrasta un Double DQN compacto para la estación cartesiana M26."""

from argparse import ArgumentParser
import csv
from dataclasses import dataclass
import json
from math import sqrt
from pathlib import Path
import resource
from time import perf_counter

import numpy as np

from entorno_dqn import BancoCartesiano, ELEVACION_M, LIMITE_PASOS
from politica_dqn import ACCIONES, DIRECCIONES, FASES, N_ENTRADAS, PARAMETROS, PASO_M, TOLERANCIA_M, propagar


ANCHO_OCULTO = 48
TASA = .0008
DESCUENTO = .97
LOTE = 96
TAM_MEMORIA = 24_000
CALENTAMIENTO = 512
PERIODO_GRADIENTE = 4
PERIODO_OBJETIVO = 200
SEMILLA_VAL = 100_000
SEMILLA_TEST = 200_000


def valores_continuacion(valores_objetivo, mascara, terminal, valores_activos=None):
    """Siguiente valor Q válido para DQN o Double DQN si se aporta la red activa."""
    valores_seleccion = valores_objetivo if valores_activos is None else valores_activos
    elegida = np.argmax(np.where(mascara, valores_seleccion, -np.inf), axis=1)
    valor = valores_objetivo[np.arange(len(elegida)), elegida]
    return np.where(terminal | ~mascara.any(axis=1), 0., valor)


class Memoria:
    def __init__(self):
        self.estado = np.empty((TAM_MEMORIA, N_ENTRADAS), dtype=np.float32)
        self.siguiente = np.empty_like(self.estado)
        self.accion = np.empty(TAM_MEMORIA, dtype=int)
        self.recompensa = np.empty(TAM_MEMORIA, dtype=np.float32)
        self.terminal = np.empty(TAM_MEMORIA, dtype=bool)
        self.escrituras = 0

    def registrar(self, estado, accion, recompensa, siguiente, terminal):
        i = self.escrituras % TAM_MEMORIA
        self.estado[i], self.accion[i], self.recompensa[i] = estado, accion, recompensa
        self.siguiente[i], self.terminal[i] = siguiente, terminal
        self.escrituras += 1

    def lote(self, rng):
        i = rng.integers(min(TAM_MEMORIA, self.escrituras), size=LOTE)
        return self.estado[i], self.accion[i], self.recompensa[i], self.siguiente[i], self.terminal[i]


class DobleDQN:
    def __init__(self, semilla, *, doble=True):
        self.rng = np.random.default_rng(semilla)
        self.doble = doble
        self.pesos = []
        capas = (N_ENTRADAS, ANCHO_OCULTO, ANCHO_OCULTO, len(ACCIONES))
        for entradas, salidas in zip(capas[:-1], capas[1:], strict=True):
            matriz = (self.rng.standard_normal((entradas, salidas)) * sqrt(2 / entradas)).astype(np.float32)
            self.pesos.extend((matriz, np.zeros(salidas, dtype=np.float32)))
        self.objetivo = [p.copy() for p in self.pesos]
        self.media = [np.zeros_like(p) for p in self.pesos]
        self.varianza = [np.zeros_like(p) for p in self.pesos]
        self.ajustes = 0

    def elegir(self, estado, mascara, exploracion=0.):
        if self.rng.random() < exploracion:
            return int(self.rng.choice(np.flatnonzero(mascara)))
        valores = propagar(estado, self.pesos)[-1]
        return int(np.argmax(np.where(mascara, valores, -np.inf)))

    def actualizar(self, memoria):
        estados, acciones, recompensa, siguiente, terminal = memoria.lote(self.rng)
        elementos = np.arange(LOTE)
        mascara = siguiente[:, -len(ACCIONES):].astype(bool)
        valores_objetivo = propagar(siguiente, self.objetivo)[-1]
        valores_activos = propagar(siguiente, self.pesos)[-1] if self.doble else None
        objetivo = recompensa + DESCUENTO * valores_continuacion(
            valores_objetivo, mascara, terminal, valores_activos,
        )

        h1, h2, q = propagar(estados, self.pesos)
        error = q[elementos, acciones] - objetivo
        derivada_q = np.zeros_like(q)
        derivada_q[elementos, acciones] = np.clip(error, -1., 1.) / LOTE
        derivada_h2 = (derivada_q @ self.pesos[4].T) * (h2 > 0.)
        derivada_h1 = (derivada_h2 @ self.pesos[2].T) * (h1 > 0.)
        gradientes = (estados.T @ derivada_h1, derivada_h1.sum(axis=0),
                      h1.T @ derivada_h2, derivada_h2.sum(axis=0), h2.T @ derivada_q, derivada_q.sum(axis=0))

        self.ajustes += 1
        beta_1, beta_2 = .9, .999
        for p, m, v, grad in zip(self.pesos, self.media, self.varianza, gradientes, strict=True):
            m *= beta_1
            m += (1. - beta_1) * grad
            v *= beta_2
            v += (1. - beta_2) * grad ** 2
            escala = np.sqrt(v / (1. - beta_2 ** self.ajustes)) + 1.e-8
            p -= TASA * (m / (1. - beta_1 ** self.ajustes)) / escala
        if self.ajustes % PERIODO_OBJETIVO == 0:
            for objetivo, peso in zip(self.objetivo, self.pesos, strict=True):
                objetivo[:] = peso

        magnitud = np.abs(error)
        return float(np.where(magnitud < 1., .5 * error ** 2, magnitud - .5).mean())


@dataclass
class Resultado:
    semilla: int
    exito: bool
    pasos: int
    fase_final: int
    retorno: float
    distancia_m: float
    vetos: int
    vetos_en_ruta: int
    con_interferencia: bool


def resultado(semilla, tarea):
    return Resultado(semilla, tarea.fase == len(FASES), tarea.pasos, tarea.fase, tarea.retorno,
                     tarea.marcha_m, tarea.vetos, tarea.vetos_en_ruta, tarea.caja is not None)


def convencional(error_m, mascara):
    """Mueve primero el eje con mayor error y favorece elevar en caso de empate."""
    avance = DIRECCIONES @ error_m
    puntuacion = np.where(avance > TOLERANCIA_M, avance, -1. - np.abs(avance))
    puntuacion[4] += .0001
    return int(np.argmax(np.where(mascara, puntuacion, -np.inf)))


def evaluar(pesos, semilla_primer_episodio, episodios, dominio):
    registros = []
    for semilla in range(semilla_primer_episodio, semilla_primer_episodio + episodios):
        tarea = BancoCartesiano(semilla, dominio)
        while not tarea.finalizado:
            estado, mascara = tarea.observar()
            if not mascara.any():
                break
            if pesos is None:
                accion = convencional(tarea.error, mascara)
            else:
                valores = propagar(estado, pesos)[-1]
                accion = int(np.argmax(np.where(mascara, valores, -np.inf)))
            tarea.paso(accion)
        registros.append(resultado(semilla, tarea))
    return registros


def entrenar(semilla, episodios, n_validacion):
    red, memoria = DobleDQN(semilla), Memoria()
    rng = np.random.default_rng(10_000 + semilla)
    historia, validaciones = [], []
    mejor, clave_mejor = None, None
    intervalo = max(50, episodios // 6)
    for episodio in range(1, episodios + 1):
        semilla_tarea = int(rng.integers(1_000_000, 2_000_000_000))
        tarea = BancoCartesiano(semilla_tarea, "ajuste")
        exploracion = max(.06, 1. - (episodio - 1) / max(1., .75 * episodios))
        perdidas = []
        estado, mascara = tarea.observar()
        while not tarea.finalizado and mascara.any():
            accion = red.elegir(estado, mascara, exploracion)
            recompensa = tarea.paso(accion)
            siguiente, mascara = tarea.observar()
            memoria.registrar(estado, accion, recompensa, siguiente, tarea.finalizado)
            if memoria.escrituras >= CALENTAMIENTO and memoria.escrituras % PERIODO_GRADIENTE == 0:
                perdidas.append(red.actualizar(memoria))
            estado = siguiente
        datos = vars(resultado(semilla_tarea, tarea))
        historia.append({"semilla_red": semilla, "episodio": episodio, "epsilon": exploracion,
                         "perdida_huber": float(np.mean(perdidas)) if perdidas else "", **datos})
        if episodio % intervalo == 0 or episodio == episodios:
            validacion = resumir(evaluar(red.pesos, SEMILLA_VAL, n_validacion, "ajuste"))
            tasa = validacion["fraccion_exito"]
            pasos = validacion["pasos_exito_media"]
            clave = (tasa, -pasos if pasos is not None else -LIMITE_PASOS)
            validaciones.append({"semilla_red": semilla, "episodio": episodio, **validacion})
            if clave_mejor is None or clave > clave_mejor:
                mejor, clave_mejor = [p.copy() for p in red.pesos], clave
            print(f"Semilla {semilla}, episodio {episodio}, validación {tasa:.1%}", flush=True)
    return mejor, clave_mejor, historia, validaciones


def wilson(n, cantidad):
    z = 1.959963984540054
    p = n / cantidad
    denominador = 1 + z * z / cantidad
    centro = (p + z * z / (2 * cantidad)) / denominador
    radio = z * sqrt(p * (1. - p) / cantidad + z * z / (4. * cantidad ** 2)) / denominador
    return max(0., centro - radio), min(1., centro + radio)


def resumir(filas):
    exitos = [r for r in filas if r.exito]
    pasos = [r.pasos for r in exitos]
    distancia = [r.distancia_m for r in exitos]
    return {"episodios": len(filas), "exitos": len(exitos), "fraccion_exito": len(exitos) / len(filas),
            "ic95_wilson": wilson(len(exitos), len(filas)),
            "pasos_exito_media": float(np.mean(pasos)) if pasos else None,
            "pasos_exito_p95": float(np.percentile(pasos, 95)) if pasos else None,
            "distancia_exito_media_m": float(np.mean(distancia)) if distancia else None,
            "retorno_medio": float(np.mean([r.retorno for r in filas])),
            "vetos": sum(r.vetos for r in filas), "vetos_en_ruta": sum(r.vetos_en_ruta for r in filas),
            "exitos_por_fase": [sum(r.fase_final > k for r in filas) for k in range(len(FASES))]}


def estadisticas(filas):
    return {"total": resumir(filas), "con_interferencia": resumir([r for r in filas if r.con_interferencia]),
            "sin_interferencia": resumir([r for r in filas if not r.con_interferencia])}


def guardar_csv(destino, filas):
    with destino.open("w", encoding="utf-8", newline="") as archivo:
        salida = csv.DictWriter(archivo, fieldnames=tuple(filas[0]))
        salida.writeheader()
        salida.writerows(filas)


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("destino", type=Path)
    cli.add_argument("--episodios", type=int, default=900)
    cli.add_argument("--semillas", nargs="+", type=int, default=[13, 29, 47])
    cli.add_argument("--validacion", type=int, default=40)
    cli.add_argument("--ensayos", type=int, default=120)
    argumentos = cli.parse_args()
    if argumentos.episodios < 50 or argumentos.validacion < 12 or argumentos.ensayos < 12:
        cli.error("Se requieren al menos 50 episodios de entrenamiento y 12 en cada conjunto reservado.")
    t0 = perf_counter()
    destino = argumentos.destino
    destino.mkdir(parents=True, exist_ok=True)
    candidatos, registros, validacion = [], [], []
    for semilla in argumentos.semillas:
        pesos, criterio, historia, puntos = entrenar(semilla, argumentos.episodios, argumentos.validacion)
        candidatos.append((semilla, pesos, criterio))
        registros.extend(historia)
        validacion.extend(puntos)
    semilla, pesos, criterio = max(candidatos, key=lambda c: c[2])
    np.savez_compressed(destino / "pesos_dqn_m26.npz", **dict(zip(PARAMETROS, pesos, strict=True)))
    convencionales = evaluar(None, SEMILLA_TEST, argumentos.ensayos, "contraste")
    comparados = []
    for semilla_red, candidato, _ in candidatos:
        prueba = evaluar(candidato, SEMILLA_TEST, argumentos.ensayos, "contraste")
        comparados.append((semilla_red, prueba))
    elegidos = next(v for s, v in comparados if s == semilla)
    ensayos = [{"metodo": "convencional", "semilla_red": "", **vars(r)} for r in convencionales]
    ensayos += [{"metodo": "doble_dqn", "semilla_red": s, **vars(r)} for s, prueba in comparados for r in prueba]
    guardar_csv(destino / "entrenamiento_dqn_m26.csv", registros)
    guardar_csv(destino / "validacion_dqn_m26.csv", validacion)
    guardar_csv(destino / "ensayos_dqn_m26.csv", ensayos)
    repeticiones = {str(s): estadisticas(prueba) for s, prueba in comparados}
    metricas = {
        "algoritmo": "Double DQN", "arquitectura": [N_ENTRADAS, ANCHO_OCULTO, ANCHO_OCULTO, len(ACCIONES)],
        "parametros_entrenables": int(sum(p.size for p in pesos)), "activacion_oculta": "ReLU",
        "descuento": DESCUENTO, "tasa_adam": TASA, "lote": LOTE, "transiciones_memoria": TAM_MEMORIA,
        "periodo_actualizacion_objetivo": PERIODO_OBJETIVO, "pasos_por_gradiente": PERIODO_GRADIENTE,
        "exploracion_minima": .06, "escala_paso_m": PASO_M, "tolerancia_m": TOLERANCIA_M,
        "elevacion_m": ELEVACION_M, "limite_pasos": LIMITE_PASOS,
        "semillas_optimizador": argumentos.semillas, "semilla_elegida_validacion": semilla,
        "criterio_validacion_elegido": criterio, "episodios_por_red": argumentos.episodios,
        "semillas_validacion": [SEMILLA_VAL, SEMILLA_VAL + argumentos.validacion - 1],
        "semillas_prueba": [SEMILLA_TEST, SEMILLA_TEST + argumentos.ensayos - 1],
        "dqn_elegido": estadisticas(elegidos), "convencional": estadisticas(convencionales),
        "prueba_por_semilla_red": repeticiones,
        "pares": {"exito_ambos": sum(d.exito and c.exito for d, c in zip(elegidos, convencionales, strict=True)),
                  "solo_dqn": sum(d.exito and not c.exito for d, c in zip(elegidos, convencionales, strict=True)),
                  "solo_convencional": sum(c.exito and not d.exito for d, c in zip(elegidos, convencionales, strict=True))},
        "pared_s": perf_counter() - t0, "pico_rss_kib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
    }
    (destino / "metricas_dqn_m26.json").write_text(json.dumps(metricas, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({"semilla": semilla, "dqn": metricas["dqn_elegido"]["total"],
                      "convencional": metricas["convencional"]["total"], "pared_s": metricas["pared_s"]}, indent=2))


if __name__ == "__main__":
    main()
