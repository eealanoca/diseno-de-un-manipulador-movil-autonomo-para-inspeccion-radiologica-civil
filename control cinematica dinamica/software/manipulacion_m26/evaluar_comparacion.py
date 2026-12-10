"""Evalúa las políticas cartesianas congeladas en un contraste pareado."""

from argparse import ArgumentParser
from dataclasses import dataclass
import csv
from hashlib import sha256
from itertools import combinations
import json
from pathlib import Path
import platform
import resource
from time import perf_counter, perf_counter_ns

import numpy as np
from scipy.stats import binomtest

from entrenar_dqn import DESCUENTO, SEMILLA_TEST, convencional, evaluar as evaluar_pesos, resumir, wilson
from entorno_dqn import BancoCartesiano, LIMITE_PASOS, SEPARACION_M
from politica_dqn import ACCIONES, DIRECCIONES, FASES, PoliticaDQN


METODOS = ("doble_dqn", "dqn", "regla_cartesiana")
ESTRATOS = ("total", "con_interferencia", "sin_interferencia")
TRASLADO = FASES.index("trasladar")
VECTORES = ("pos_x", "neg_x", "pos_y", "neg_y", "pos_z", "neg_z")
DESTINO = "comparacion_dqn"
REPLICAS = 10_000
SEMILLA_BOOTSTRAP = 81471


@dataclass(slots=True)
class Decision:
    fase: int
    accion: int
    permitidos: np.ndarray
    valores_q: np.ndarray | None
    recompensa: float
    tiempo_us: float
    vetos: int
    vetos_en_ruta: int
    inicio: np.ndarray
    fin: np.ndarray
    distancia_obstaculo_m: float | None = None
    retorno_restante: float = 0.

    @property
    def q_elegido(self):
        return None if self.valores_q is None else float(self.valores_q[self.accion])

    @property
    def error_q(self):
        return None if self.valores_q is None else self.q_elegido - self.retorno_restante


def distancia_segmento_caja(inicio, fin, caja):
    """Distancia euclidiana exacta de un segmento axial a una caja alineada."""
    inferior, superior = caja
    separacion = np.maximum.reduce((inferior - np.maximum(inicio, fin),
                                    np.minimum(inicio, fin) - superior, np.zeros(3)))
    return float(np.linalg.norm(separacion))


def medir_episodio(banco, politica):
    decisiones = []
    inicio = banco.posicion.copy()
    t0 = perf_counter_ns()
    while not banco.finalizado:
        mascara, vetos, vetos_en_ruta = banco.compuerta()
        if not mascara.any():
            break
        error, fase = banco.error, banco.fase
        t_decision = perf_counter_ns()
        if politica is None:
            accion = convencional(error, mascara)
            valores = None
        else:
            accion, valores = politica.elegir(error, fase, mascara)
        tiempo_us = (perf_counter_ns() - t_decision) / 1.e3
        recompensa = banco.paso(accion)
        fin = banco.posicion.copy()
        decisiones.append(Decision(fase, accion, mascara, valores, recompensa, tiempo_us,
                                   vetos, vetos_en_ruta, inicio, fin))
        inicio = fin
    return decisiones, (perf_counter_ns() - t0) / 1.e6


def episodio(semilla, metodo, semilla_red, politica):
    banco = BancoCartesiano(semilla, "contraste")
    decisiones, planificacion_ms = medir_episodio(banco, politica)
    caja = None if banco.caja is None else (banco.caja[0] + SEPARACION_M, banco.caja[1] - SEPARACION_M)
    retorno = 0.
    for d in reversed(decisiones):
        retorno = d.recompensa + DESCUENTO * retorno
        d.retorno_restante = retorno
        if caja is not None:
            d.distancia_obstaculo_m = distancia_segmento_caja(d.inicio, d.fin, caja)
    durante_traslado = [d for d in decisiones if d.fase == TRASLADO]
    # Se redondean las coordenadas a 1 nm para comparar visitas sin error numérico.
    posiciones = {tuple(np.round(d.inicio, 9)) for d in durante_traslado}
    acciones = [DIRECCIONES[d.accion] for d in durante_traslado]
    exitoso = banco.fase == len(FASES)
    motivo = ("exito" if exitoso else "limite_pasos" if banco.pasos == LIMITE_PASOS
              else "sin_acciones_admisibles")
    fila = dict(metodo=metodo, semilla_red=semilla_red, semilla_caso=semilla,
                con_interferencia=caja is not None, exito=exitoso, motivo_terminal=motivo,
                fase_final=banco.fase, pasos=banco.pasos, distancia_m=banco.marcha_m,
                retorno=banco.retorno, retorno_descontado=retorno, planificacion_ms=planificacion_ms,
                vetos_geometricos=banco.vetos, vetos_geometricos_en_ruta=banco.vetos_en_ruta,
                pasos_traslado=len(durante_traslado),
                visitas_repetidas_traslado=len(durante_traslado) - len(posiciones),
                inversiones_traslado=sum(int(a @ b == -1) for a, b in zip(acciones, acciones[1:])))
    agregar_geometria(fila, decisiones, "")
    agregar_geometria(fila, durante_traslado, "_traslado")
    return fila, decisiones


def agregar_geometria(fila, decisiones, sufijo):
    distancias = [d.distancia_obstaculo_m for d in decisiones if d.distancia_obstaculo_m is not None]
    fila[f"segmentos_con_caja{sufijo}"] = len(distancias)
    fila[f"segmentos_contacto_aabb{sufijo}"] = distancias.count(0.)
    fila[f"distancia_obstaculo_min{sufijo or '_total'}_m"] = min(distancias, default=None)


def estadisticos(valores):
    valores = [v for v in valores if v is not None]
    if not valores:
        return dict(n=0, media=None, p05=None, mediana=None, p95=None, minimo=None, maximo=None)
    p05, mediana, p95 = np.percentile(valores, (5, 50, 95))
    return dict(n=len(valores), media=float(np.mean(valores)), p05=float(p05),
                mediana=float(mediana), p95=float(p95),
                minimo=float(min(valores)), maximo=float(max(valores)))


def error_q(episodios):
    errores = [[d.error_q for d in decisiones if d.valores_q is not None] for decisiones in episodios]
    por_caso = [float(np.mean(e)) for e in errores if e]
    error = np.asarray([v for e in errores for v in e])
    if not error.size:
        return dict(n_decisiones=0, n_episodios=0, sesgo=None, mae=None, rmse=None,
                    sesgo_medio_por_episodio=None, de_sesgo_por_episodio=None,
                    sobreestimaciones=0)
    return dict(n_decisiones=error.size, n_episodios=len(por_caso), sesgo=float(error.mean()),
                mae=float(np.abs(error).mean()), rmse=float(np.sqrt(np.mean(np.square(error)))),
                sesgo_medio_por_episodio=float(np.mean(por_caso)),
                de_sesgo_por_episodio=float(np.std(por_caso, ddof=1)) if len(por_caso) > 1 else None,
                sobreestimaciones=int((error > 0).sum()))


def proporcion(numerador, denominador):
    return numerador / denominador if denominador else None


def tasas_fase(filas, indice):
    # fase_final cuenta hitos completados. El hito activo también fue alcanzado como fase.
    alcanzadas = sum(f["fase_final"] >= indice for f in filas)
    completadas = sum(f["fase_final"] > indice for f in filas)
    return dict(alcanzadas=alcanzadas, completadas=completadas,
                fraccion_episodios=proporcion(completadas, len(filas)),
                fraccion_alcanzadas=proporcion(completadas, alcanzadas))


def resumen(casos):
    filas = [f for f, _ in casos]
    exitos = [f for f in filas if f["exito"]]
    trazas = [d for _, d in casos]
    total = len(filas)
    resumen_q = error_q(trazas)
    decisiones_q = [d for traza in trazas for d in traza if d.valores_q is not None]
    margenes = []
    for d in decisiones_q:
        opciones = np.sort(d.valores_q[d.permitidos])
        if opciones.size > 1:
            margenes.append(float(opciones[-1] - opciones[-2]))
    agregados = ("vetos_geometricos", "vetos_geometricos_en_ruta", "segmentos_con_caja",
                 "segmentos_con_caja_traslado", "segmentos_contacto_aabb", "segmentos_contacto_aabb_traslado",
                 "visitas_repetidas_traslado", "inversiones_traslado")
    return {
        "episodios": total, "exitos": len(exitos), "fraccion_exito": proporcion(len(exitos), total),
        "exitos_sin_contacto_tcp": sum(f["segmentos_contacto_aabb"] == 0 for f in exitos),
        "episodios_con_contacto_tcp": sum(f["segmentos_contacto_aabb"] > 0 for f in filas),
        "ic95_wilson": wilson(len(exitos), total) if total else None,
        "fases": {fase: tasas_fase(filas, i) for i, fase in enumerate(FASES)},
        "fallos": {motivo: sum(f["motivo_terminal"] == motivo for f in filas)
                   for motivo in ("limite_pasos", "sin_acciones_admisibles")},
        "segmentos_ejecutados": sum(f["pasos"] for f in filas),
        "segmentos_ejecutados_traslado": sum(f["pasos_traslado"] for f in filas),
        **{nombre: sum(f[nombre] for f in filas) for nombre in agregados},
        "pasos_exito": estadisticos(f["pasos"] for f in exitos),
        "distancia_exito_m": estadisticos(f["distancia_m"] for f in exitos),
        "retorno_episodio": estadisticos(f["retorno"] for f in filas),
        "retorno_descontado_episodio": estadisticos(f["retorno_descontado"] for f in filas),
        "planificacion_ms": estadisticos(f["planificacion_ms"] for f in filas),
        "seleccion_us": estadisticos(d.tiempo_us for traza in trazas for d in traza),
        "distancia_obstaculo_min_traslado_m": estadisticos(f["distancia_obstaculo_min_traslado_m"] for f in filas),
        "distancia_obstaculo_min_total_m": estadisticos(f["distancia_obstaculo_min_total_m"] for f in filas),
        "error_q": resumen_q,
        "maximos_q_vetados": sum(not bool(d.permitidos[np.argmax(d.valores_q)]) for d in decisiones_q),
        "margen_q_admisible": estadisticos(margenes),
        "error_q_por_fase": {fase: error_q([[d for d in t if d.fase == i] for t in trazas])
                             for i, fase in enumerate(FASES)},
        "error_q_con_alternativas": error_q([[d for d in t if d.permitidos.sum() > 1] for t in trazas]),
        "error_q_por_desenlace": {k: error_q([t for f, t in casos if f["exito"] == v])
                                  for k, v in (("exito", True), ("fallo", False))},
    }


def filtrar(casos, estrato):
    return [c for c in casos if estrato == "total" or c[0]["con_interferencia"] == (estrato == "con_interferencia")]


def parear(primero, segundo):
    pares = [(a[0], b[0]) for a, b in zip(primero, segundo, strict=True)]
    if any((a["semilla_caso"], a["con_interferencia"]) != (b["semilla_caso"], b["con_interferencia"])
           for a, b in pares):
        raise ValueError("Los métodos no comparten los mismos casos en el mismo orden.")
    diferencias = np.array([int(a["exito"]) - int(b["exito"]) for a, b in pares])
    n = len(pares)
    mas = int(np.count_nonzero(diferencias == 1))
    menos = int(np.count_nonzero(diferencias == -1))
    discordantes = mas + menos
    exitos_ambos = sum(a["exito"] and b["exito"] for a, b in pares)
    salida = dict(n_pares=n, exitos_ambos=exitos_ambos, solo_primero=mas, solo_segundo=menos,
                  fallos_ambos=n - exitos_ambos - discordantes, diferencia_pp=None,
                  ic95_bootstrap_pareado_pp=None, ic95_exacto_conservador_pp=None, mcnemar_exacto_p=None)
    if not n:
        return salida
    # Clopper–Pearson simultáneo (Bonferroni) para las dos probabilidades discordantes.
    pos = binomtest(mas, n).proportion_ci(confidence_level=.975)
    neg = binomtest(menos, n).proportion_ci(confidence_level=.975)
    probabilidades = np.array([menos, n - discordantes, mas]) / n
    distribucion = np.random.default_rng(SEMILLA_BOOTSTRAP).multinomial(n, probabilidades, REPLICAS)
    bootstrap_pp = 100. * (distribucion[:, 2] - distribucion[:, 0]) / n
    salida.update(diferencia_pp=100. * (mas - menos) / n,
                  ic95_bootstrap_pareado_pp=np.percentile(bootstrap_pp, [2.5, 97.5]).tolist(),
                  ic95_exacto_conservador_pp=[100. * (pos.low - neg.high), 100. * (pos.high - neg.low)],
                  mcnemar_exacto_p=binomtest(mas, discordantes).pvalue if discordantes else 1.)
    return salida


def cargar_modelos(protocolo):
    datos = json.loads(protocolo.read_text(encoding="utf-8"))
    modelos = datos["modelos"]
    politicas = {}
    for meta in modelos:
        identificador = meta["metodo"], meta["semilla_red"]
        peso = protocolo.parent / meta["pesos"]
        if identificador in politicas or sha256(peso.read_bytes()).hexdigest() != meta["sha256"]:
            raise ValueError(f"Identificador duplicado o archivo de pesos alterado. {peso}")
        politicas[identificador] = PoliticaDQN(peso)
    muestras = [{semilla for modelo, semilla in politicas if modelo == metodo} for metodo in METODOS[:2]]
    if not muestras[0] or muestras[0] != muestras[1] or len(politicas) != 2 * len(muestras[0]):
        raise ValueError("DQN y Double DQN deben compartir un conjunto de semillas de ajuste.")
    elegidas = {}
    for metodo in METODOS[:2]:
        conjunto = [m for m in modelos if m["metodo"] == metodo]
        mejor = max(conjunto, key=criterio_seleccion)
        elegidas[metodo] = mejor["semilla_red"]
    return politicas, elegidas


def criterio_seleccion(modelo):
    validacion = modelo["criterio_validacion"]
    pasos = validacion["pasos_exito_media"]
    return (validacion["exitos"], -pasos if pasos is not None else -LIMITE_PASOS,
            -modelo["pasos_registro"], -modelo["semilla_red"])


def validar_por_condicion(protocolo, salida):
    carpeta = protocolo.parent
    datos = json.loads(protocolo.read_text(encoding="utf-8"))
    inicio, fin = datos["semillas_validacion"]
    n = fin - inicio + 1
    with (carpeta / "validacion.csv").open(encoding="utf-8", newline="") as archivo:
        registros = list(csv.DictReader(archivo))
    registros.append(dict(metodo="regla_cartesiana", semilla_red="", pasos_ambientales="",
                          exitos=datos["regla_validacion"]["exitos"],
                          retorno_medio=datos["regla_validacion"]["retorno_medio"], pesos=None))
    with (salida / "validacion_por_condicion.csv").open("w", encoding="utf-8", newline="") as archivo:
        claves = ("metodo", "semilla_red", "pasos_ambientales")
        campos = (*claves, "condicion", "episodios", "exitos", "fraccion_exito", "retorno_medio")
        tabla = csv.DictWriter(archivo, campos)
        tabla.writeheader()
        for registro in registros:
            pesos = registro["pesos"]
            politica = PoliticaDQN(carpeta / pesos) if pesos else None
            resultados = evaluar_pesos(politica.parametros if politica else None, inicio, n, "ajuste")
            contraste = resumir(resultados)
            if (contraste["exitos"] != int(registro["exitos"]) or
                    not np.isclose(contraste["retorno_medio"], float(registro["retorno_medio"]))):
                raise ValueError(f"La instantánea no reproduce su validación: {pesos}")
            for condicion in ESTRATOS:
                casos = [r for r in resultados
                         if condicion == "total" or r.con_interferencia == (condicion == "con_interferencia")]
                if not casos:
                    continue
                resumen_condicion = resumir(casos)
                tabla.writerow({k: registro[k] for k in claves} | {"condicion": condicion}
                               | {k: resumen_condicion[k] for k in campos[4:]})


def guardar_decisiones(destino, casos):
    claves = ("metodo", "semilla_red", "semilla_caso", "con_interferencia")
    campos = (*claves, "paso", "fase", "accion", "admisibles", "q_elegido", "retorno_descontado_restante",
              "error_q", "recompensa", "tiempo_seleccion_us", "distancia_segmento_obstaculo_m",
              "vetos_geometricos", "vetos_geometricos_en_ruta",
              *(f"permite_{eje}" for eje in VECTORES), *(f"q_{eje}" for eje in VECTORES),
              "inicio_x_m", "inicio_y_m", "inicio_z_m", "fin_x_m", "fin_y_m", "fin_z_m")
    with destino.open("w", encoding="utf-8", newline="") as archivo:
        salida = csv.writer(archivo)
        salida.writerow(campos)
        for fila, decisiones in casos:
            identificadores = tuple(fila[k] for k in claves)
            for i, d in enumerate(decisiones, start=1):
                valores = d.valores_q if d.valores_q is not None else [None] * len(ACCIONES)
                salida.writerow((*identificadores, i, FASES[d.fase], ACCIONES[d.accion], d.permitidos.sum(),
                                d.q_elegido, d.retorno_restante, d.error_q, d.recompensa, d.tiempo_us,
                                d.distancia_obstaculo_m, d.vetos, d.vetos_en_ruta,
                                *d.permitidos.astype(int), *valores, *d.inicio, *d.fin))


def evaluar(protocolo, salida, n):
    t0 = perf_counter()
    politicas, elegidas = cargar_modelos(protocolo)
    politicas["regla_cartesiana", None] = None
    # Un calentamiento por modelo carece de escenarios reservados para la prueba.
    for politica in politicas.values():
        medir_episodio(BancoCartesiano(SEMILLA_TEST - 1, "contraste"), politica)
    grupos = {identificador: [] for identificador in politicas}
    orden = tuple(politicas)
    for i, semilla_caso in enumerate(range(SEMILLA_TEST, SEMILLA_TEST + n)):
        inicio = i % len(orden)
        for metodo, semilla_red in orden[inicio:] + orden[:inicio]:
            identificador = metodo, semilla_red
            caso = episodio(semilla_caso, metodo, semilla_red, politicas[identificador])
            grupos[identificador].append(caso)
    informes = {k: {e: resumen(filtrar(c, e)) for e in ESTRATOS} for k, c in grupos.items()}
    elecciones = {m: grupos[m, elegidas.get(m)] for m in METODOS}
    comparaciones = {f"{a}_vs_{b}": {e: parear(filtrar(elecciones[a], e), filtrar(elecciones[b], e))
                                    for e in ESTRATOS}
                    for a, b in combinations(METODOS, 2)}
    salida.mkdir(parents=True, exist_ok=True)
    casos = [c for grupo in grupos.values() for c in grupo]
    with (salida / "comparacion_episodios.csv").open("w", encoding="utf-8", newline="") as archivo:
        escritor = csv.DictWriter(archivo, tuple(casos[0][0]))
        escritor.writeheader()
        escritor.writerows(f for f, _ in casos)
    guardar_decisiones(salida / "comparacion_decisiones.csv", casos)
    datos = {
        "metadatos": {
            "semillas_casos": [SEMILLA_TEST, SEMILLA_TEST + n - 1],
            "descuento": DESCUENTO, "limite_acciones": LIMITE_PASOS,
            "inflado_aabb_por_eje_m": SEPARACION_M,
            "semilla_bootstrap": SEMILLA_BOOTSTRAP, "replicas_bootstrap": REPLICAS,
            "sha256_protocolo_entrenamiento": sha256(protocolo.read_bytes()).hexdigest(),
            "geometria": ("TCP puntual y caja axial fija en marco base. Se mide el segmento contra la caja "
                          "original antes del inflado. La compuerta aplica la caja inflada solo en el traslado."),
            "planificacion_ms": ("Tiempo de pared local del lazo completo de selección y avance en el banco, "
                                 "con compuerta y captura mínima de traza."),
            "seleccion_us": ("Tiempo de pared de una decisión con error y permisos disponibles. Incluye "
                             "codificación, propagación y selección en las redes."),
            "definicion_error_q": "Q elegido menos retorno descontado restante de la misma trayectoria.",
            "version_python": platform.python_version(), "version_numpy": np.__version__,
            "pared_s": perf_counter() - t0, "pico_rss_kib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        },
        "redes_elegidas_validacion": elegidas,
        "resumen_por_metodo": {m: informes[m, elegidas.get(m)] for m in METODOS},
        "resumen_por_semilla_red": {m: {str(s): informe for (metodo, s), informe in informes.items() if metodo == m}
                                   for m in METODOS[:2]},
        "comparaciones_pareadas": comparaciones,
    }
    (salida / "comparacion_politicas.json").write_text(
        json.dumps(datos, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    return datos


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("estudio", type=Path)
    cli.add_argument("--protocolo", type=Path)
    cli.add_argument("--salida", type=Path)
    cli.add_argument("--ensayos", type=int, default=120)
    cli.add_argument("--curvas", action="store_true", help="Repite la validación de cada instantánea por condición.")
    args = cli.parse_args()
    if args.ensayos < 1:
        cli.error("Se requiere al menos un caso de prueba.")
    predeterminado = args.estudio / DESTINO
    protocolo = args.protocolo or predeterminado / "protocolo_entrenamiento.json"
    salida = args.salida or predeterminado
    datos = evaluar(protocolo, salida, args.ensayos)
    if args.curvas:
        validar_por_condicion(protocolo, salida)
    print(json.dumps({m: {"semilla": datos["redes_elegidas_validacion"].get(m),
                         "exitos": r["total"]["exitos"], "episodios": r["total"]["episodios"]}
                      for m, r in datos["resumen_por_metodo"].items()}, indent=2))


if __name__ == "__main__":
    main()
