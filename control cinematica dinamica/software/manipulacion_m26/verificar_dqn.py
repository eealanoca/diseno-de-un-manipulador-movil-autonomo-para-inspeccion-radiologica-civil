"""Repite el contraste con el peso exportado y verifica las decisiones de inferencia."""

from argparse import ArgumentParser
import csv
from hashlib import sha256
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np

from entrenar_dqn import convencional, resultado
from entorno_dqn import BancoCartesiano
from politica_dqn import ACCIONES, FASES, PoliticaDQN


def verificar_plan(carpeta, politica, huella):
    escena = json.loads((carpeta / "escena.json").read_text(encoding="utf-8"))
    if escena["hash_pesos"] != huella:
        raise ValueError("La maniobra del brazo usa una política distinta de la evaluada.")
    cantidades = {fase: {"decisiones": 0, "con_alternativas": 0, "difieren_de_heuristica": 0}
                  for fase in FASES}
    with (carpeta / "decisiones_brazo.jsonl").open(encoding="utf-8") as archivo:
        for linea in archivo:
            datos = json.loads(linea)
            error = np.array(datos["meta_local_m"]) - datos["tcp_local_m"]
            mascara = np.asarray(datos["admisibles"], dtype=bool)
            fase = datos["fase"]
            accion, valores = politica.elegir(error, fase, mascara)
            if accion != datos["accion"] or not np.allclose(valores, datos["q_valor"], atol=2.e-6, rtol=0.):
                raise ValueError(f"La política exportada no reproduce el plan de brazo en fase {fase}.")
            cuentas = cantidades[FASES[fase]]
            cuentas["decisiones"] += 1
            cuentas["con_alternativas"] += int(mascara.sum() >= 2)
            cuentas["difieren_de_heuristica"] += int(accion != convencional(error, mascara))
    if not sum(c["decisiones"] for c in cantidades.values()):
        raise ValueError("El plan de brazo debe contener decisiones de la política.")
    return {"por_fase": cantidades, **{k: sum(c[k] for c in cantidades.values()) for k in
                                     ("decisiones", "con_alternativas", "difieren_de_heuristica")}}


def verificar(carpeta):
    metricas = json.loads((carpeta / "metricas_dqn_m26.json").read_text(encoding="utf-8"))
    semilla_red = metricas["semilla_elegida_validacion"]
    archivo_pesos = carpeta / "pesos_dqn_m26.npz"
    politica = PoliticaDQN(archivo_pesos)
    with (carpeta / "ensayos_dqn_m26.csv").open(encoding="utf-8", newline="") as archivo:
        ensayos = [f for f in csv.DictReader(archivo) if f["semilla_red"] == str(semilla_red)]
    tiempos, elecciones = [], np.zeros(len(ACCIONES), dtype=int)
    alternativas, discrepancias, exitos = 0, 0, 0
    for fila in ensayos:
        semilla = int(fila["semilla"])
        banco = BancoCartesiano(semilla, "contraste")
        while not banco.finalizado:
            _, mascara = banco.observar()
            if not mascara.any():
                break
            t0 = perf_counter_ns()
            accion, valores = politica.elegir(banco.error, banco.fase, mascara)
            tiempos.append((perf_counter_ns() - t0) / 1.e3)
            if not mascara[accion] or valores[accion] != max(valores[mascara]):
                raise ValueError(f"La orden no maximiza Q entre las opciones permitidas. Semilla {semilla}.")
            alternativas += mascara.sum() >= 2
            discrepancias += accion != convencional(banco.error, mascara)
            elecciones[accion] += 1
            banco.paso(accion)
        registro = resultado(semilla, banco)
        if registro.exito != (fila["exito"] == "True") or registro.pasos != int(fila["pasos"]):
            raise ValueError(f"La política exportada difiere de la evaluación original. Semilla {semilla}.")
        if abs(registro.retorno - float(fila["retorno"])) > 1.e-9:
            raise ValueError(f"Retorno incompatible con la evaluación. Semilla {semilla}.")
        exitos += registro.exito
    huella = sha256(archivo_pesos.read_bytes()).hexdigest()
    informe = {"sha256_pesos": huella, "ensayos": len(ensayos), "exitos": exitos,
               "decisiones": len(tiempos), "decisiones_con_alternativas": int(alternativas),
               "decisiones_distintas_heuristica_misma_observacion": discrepancias,
               "cantidad_por_accion": dict(zip(ACCIONES, elecciones.tolist(), strict=True)),
               "inferencia_us_mediana": float(np.median(tiempos)),
               "inferencia_us_p95": float(np.percentile(tiempos, 95))}
    brazo = carpeta / "brazo"
    if (brazo / "escena.json").is_file() and (brazo / "decisiones_brazo.jsonl").is_file():
        informe["plan_brazo"] = verificar_plan(brazo, politica, huella)
    return informe


if __name__ == "__main__":
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("estudio", type=Path)
    carpeta = cli.parse_args().estudio
    texto = json.dumps(verificar(carpeta), indent=2, allow_nan=False) + "\n"
    (carpeta / "verificacion_dqn_m26.json").write_text(texto, encoding="utf-8")
    print(texto, end="")
