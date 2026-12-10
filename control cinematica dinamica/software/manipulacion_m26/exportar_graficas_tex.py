"""Exporta los registros M26 para las figuras y tablas de la tesis."""

import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import csv
import json
from math import comb, isclose, isfinite, sqrt
from pathlib import Path
from statistics import fmean, median, stdev


FASES_BRAZO = (
    "desplegar", "aproximar", "tomar", "levantar", "transferir", "depositar", "retirar", "estibar",
)
DIRECCIONES = ("+X", "-X", "+Y", "-Y", "+Z", "-Z")


def leer(archivo):
    with archivo.open(encoding="utf-8", newline="") as entrada:
        return list(csv.DictReader(entrada))


def guardar(destino, campos, filas):
    with destino.open("w", encoding="utf-8", newline="") as salida:
        writer = csv.writer(salida, lineterminator="\n")
        writer.writerow(campos)
        writer.writerows(filas)


def entrenamiento(estudio, destino, semillas, n):
    datos = defaultdict(list)
    for fila in leer(estudio / "entrenamiento_dqn_m26.csv"):
        datos[int(fila["semilla_red"])].append(fila)
    if any([int(f["episodio"]) for f in datos[s]] != list(range(1, n + 1)) for s in semillas):
        raise ValueError("El historial no cubre consecutivamente los episodios declarados.")
    filas = []
    for i in range(19, n, 10):
        ventana = [datos[s][max(0, i - 39):i + 1] for s in semillas]
        retorno = [fmean(float(f["retorno"]) for f in v) for v in ventana]
        huber = [fmean(float(f["perdida_huber"]) for f in v if f["perdida_huber"]) for v in ventana]
        filas.append((i + 1, *(f"{x:.7f}" for x in retorno + huber)))
    guardar(destino / "entrenamiento.csv", ("ep", *(f"r{s}" for s in semillas),
                                             *(f"h{s}" for s in semillas)), filas)
    validacion = {(int(f["episodio"]), int(f["semilla_red"])): 100 * float(f["fraccion_exito"])
                  for f in leer(estudio / "validacion_dqn_m26.csv")}
    guardar(destino / "validacion.csv", ("ep", *(f"v{s}" for s in semillas)),
            [(i, *(validacion[i, s] for s in semillas)) for i in sorted({ep for ep, _ in validacion})])


def contraste(estudio, destino, metricas):
    semilla = str(metricas["semilla_elegida_validacion"])
    ensayos = leer(estudio / "ensayos_dqn_m26.csv")
    pasos = []
    for nombre, metodo in (("dqn_elegido", "doble_dqn"), ("convencional", "convencional")):
        resultados = [f for f in ensayos if f["metodo"] == metodo
                      and (metodo == "convencional" or f["semilla_red"] == semilla)]
        n = metricas[nombre]["total"]["episodios"]
        if len(resultados) != n or len({f["semilla"] for f in resultados}) != n:
            raise ValueError(f"Los episodios de {nombre} son incompletos o están duplicados.")
        p = [int(f["pasos"]) for f in resultados if f["exito"] == "True"]
        if len(p) != metricas[nombre]["total"]["exitos"]:
            raise ValueError(f"La cantidad de éxitos no coincide para {nombre}.")
        pasos.append(p)
        puntos = []
        for indice, caso in enumerate(("con_interferencia", "sin_interferencia", "total"), 1):
            valores = metricas[nombre][caso]
            x = 100 * valores["fraccion_exito"]
            a, b = (100 * u for u in valores["ic95_wilson"])
            puntos.append((f"{x:.6f}", indice, f"{x-a:.6f}", f"{b-x:.6f}"))
        guardar(destino / f"exito_{metodo}.csv", ("x", "y", "inferior", "superior"), puntos)
    inf, sup = min(map(min, pasos)), max(map(max, pasos))
    guardar(destino / "acciones.csv", ("pasos", "dqn", "conv"),
            [(i, *(f"{100 * sum(j <= i for j in p) / len(p):.6f}" for p in pasos))
             for i in range(inf - 1, sup + 1)])


def numero_tex(valor, decimales=2, signo=False):
    ajustado = 0. if abs(valor) < .5 * 10**(-decimales) else valor
    formato = f"{ajustado:+.{decimales}f}" if signo else f"{ajustado:.{decimales}f}"
    return formato.replace(".", "{,}")


def filas_tex(filas):
    return "\n" + "\n".join(" & ".join(map(str, fila)) + r" \\" for fila in filas) + "\n"


def resultados_absolutos(dqn, regla, metricas):
    resultados = [metricas[k] for k in ("dqn_elegido", "convencional")]
    politicas = (dqn, regla)
    filas = []
    for texto, condicion in (("Todos los escenarios", "total"),
                             ("Con interferencia", "con_interferencia"),
                             ("Sin interferencia", "sin_interferencia")):
        celdas = []
        for politica, resumen in zip(politicas, resultados, strict=True):
            datos = [fila for fila in politica.values() if condicion == "total"
                     or (fila["con_interferencia"] == "True") == (condicion == "con_interferencia")]
            valor = resumen[condicion]
            n, exitos = len(datos), sum(fila["exito"] == "True" for fila in datos)
            if (n, exitos) != (valor["episodios"], valor["exitos"]):
                raise ValueError(f"Los conteos por condición difieren del expediente para {condicion}.")
            inferior, superior = (numero_tex(100 * x) for x in valor["ic95_wilson"])
            fraccion = numero_tex(100 * exitos / n)
            celdas.append((rf"{exitos}/{n} ({fraccion}~\%)", rf"{inferior}--{superior}~\%"))
        filas.extend(((texto, celdas[0][0], celdas[1][0]),
                      (r"\quad IC del 95~\% de Wilson", celdas[0][1], celdas[1][1])))
    principal = filas_tex(filas)

    total = [r["total"] for r in resultados]
    pasos = [[int(fila["pasos"]) for fila in politica.values() if fila["exito"] == "True"]
             for politica in politicas]
    acciones = [sum(int(fila["pasos"]) for fila in politica.values()) for politica in politicas]
    acciones_con_caja = [sum(int(fila["pasos"]) for fila in politica.values()
                             if fila["con_interferencia"] == "True") for politica in politicas]
    medias_y_desviaciones = [(numero_tex(fmean(p)), numero_tex(stdev(p)) if len(p) > 1 else "--")
                              for p in pasos]
    filas = [("Acciones por éxito, media y DE", *(
        f"{media} y {desviacion}" for media, desviacion in medias_y_desviaciones)),
        ("Acciones por éxito, percentil 95", *(numero_tex(r["pasos_exito_p95"], 0) for r in total)),
        ("Longitud media por éxito [m]", *(numero_tex(r["distancia_exito_media_m"], 3) for r in total)),
        ("Retorno medio por episodio", *(numero_tex(r["retorno_medio"]) for r in total)),
        ("Acciones ejecutadas, total", *acciones),
        ("Acciones en casos con caja", *acciones_con_caja),
        ("Vetos por caja, avance y total", *(f"{r['vetos_en_ruta']} / {r['vetos']}" for r in total)),
        ("Vetos por 100 acciones en casos con caja", *(
            numero_tex(100 * r["vetos"] / denominador)
            for r, denominador in zip(total, acciones_con_caja, strict=True)))]
    return principal, filas_tex(filas)


def percentil_lineal(ordenados, probabilidad):
    indice = (len(ordenados) - 1) * probabilidad
    inferior = int(indice)
    superior = min(inferior + 1, len(ordenados) - 1)
    return ordenados[inferior] + (indice - inferior) * (ordenados[superior] - ordenados[inferior])


def resultados_pareados(dqn, regla, comunes):
    filas = []
    for nombre, clave, unidad, escala, decimales in (
            ("Acciones", "pasos", "", 1, 3), ("Longitud", "distancia_m", " [mm]", 1000, 2),
            ("Retorno acumulado", "retorno", "", 1, 4)):
        diferencias = sorted(escala * (float(dqn[k][clave]) - float(regla[k][clave])) for k in comunes)
        inferior, superior = (numero_tex(percentil_lineal(diferencias, p), decimales) for p in (.05, .95))
        media = numero_tex(fmean(diferencias), decimales, signo=True)
        filas.append((nombre + unidad, rf"${media}$", rf"$[{inferior}\,;\,{superior}]$"))
    return filas_tex(filas)


def cotejo_inferencia(estudio, dqn):
    verificacion = json.loads((estudio / "verificacion_dqn_m26.json").read_text(encoding="utf-8"))
    ensayos = len(dqn)
    decisiones = sum(int(fila["pasos"]) for fila in dqn.values())
    if (ensayos, decisiones) != (verificacion["ensayos"], verificacion["decisiones"]):
        raise ValueError("La reproducción del peso exportado no cubre las decisiones del contraste.")
    con_alternativas = verificacion["decisiones_con_alternativas"]
    distintas = verificacion["decisiones_distintas_heuristica_misma_observacion"]
    plan = verificacion["plan_brazo"]
    mediana = numero_tex(verificacion["inferencia_us_mediana"], 1)
    p95 = numero_tex(verificacion["inferencia_us_p95"], 1)
    fraccion = numero_tex(100 * distintas / con_alternativas)
    return filas_tex((
        ("Episodios reproducidos", f"{ensayos}/{ensayos}", "Contraste cartesiano"),
        ("Órdenes que maximizan $Q$ admisible", f"{decisiones}/{decisiones}", "Todas las decisiones del contraste"),
        ("Órdenes distintas de la regla", rf"{distintas}/{con_alternativas} ({fraccion}~\%)",
         "Estados visitados con dos o más opciones"),
        (r"Llamada local, mediana y P95 [\textmu s]", f"{mediana} y {p95}", "Codificación, red y selección"),
        ("Órdenes del plan nominal reproducidas", f"{plan['decisiones']}/{plan['decisiones']}",
         "Referencia del brazo 6R")))


def resumen_experimental(estudio, destino, metricas):
    transiciones = Counter()
    for fila in leer(estudio / "entrenamiento_dqn_m26.csv"):
        transiciones[int(fila["semilla_red"])] += int(fila["pasos"])
    validacion = leer(estudio / "validacion_dqn_m26.csv")
    semilla_elegida = metricas["semilla_elegida_validacion"]
    periodo = metricas["pasos_por_gradiente"]
    periodo_objetivo = metricas["periodo_actualizacion_objetivo"]
    # El calentamiento de esta revisión termina en la transición 512.
    primeras_transiciones = 512
    filas_semillas = []
    for semilla in metricas["semillas_optimizador"]:
        candidatos = [fila for fila in validacion if int(fila["semilla_red"]) == semilla]
        mejor = max(candidatos, key=lambda fila: (
            int(fila["exitos"]), -float(fila["pasos_exito_media"] or "inf")))
        total = transiciones[semilla]
        ajustes = max(0, total // periodo - (primeras_transiciones - 1) // periodo)
        prueba = metricas["prueba_por_semilla_red"][str(semilla)]
        campos = (str(semilla), f"{total:,}".replace(",", r"\,"),
                  f"{ajustes:,}".replace(",", r"\,"), str(ajustes // periodo_objetivo),
                  mejor["episodio"], f"{mejor['exitos']}/{mejor['episodios']}",
                  f"{prueba['con_interferencia']['exitos']}/{prueba['con_interferencia']['episodios']}",
                  f"{prueba['total']['exitos']}/{prueba['total']['episodios']}")
        filas_semillas.append(" & ".join(campos) + r" \\")

    dqn, convencional = {}, {}
    for fila in leer(estudio / "ensayos_dqn_m26.csv"):
        if fila["metodo"] == "convencional":
            convencional[int(fila["semilla"])] = fila
        elif fila["semilla_red"] == str(semilla_elegida):
            dqn[int(fila["semilla"])] = fila
    if dqn.keys() != convencional.keys() or any(
            dqn[s]["con_interferencia"] != convencional[s]["con_interferencia"] for s in dqn):
        raise ValueError("Los ensayos no comparten escenarios y condiciones.")
    pares = Counter((dqn[s]["exito"] == "True", convencional[s]["exito"] == "True") for s in dqn)
    a, b, c, d = (pares[x] for x in ((True, True), (True, False), (False, True), (False, False)))
    n = len(dqn)
    if (a, b, c) != tuple(metricas["pares"][clave] for clave in
                          ("exito_ambos", "solo_dqn", "solo_convencional")):
        raise ValueError("Los pares discordantes no coinciden con el expediente.")
    dif = (b - c) / n
    discordantes = b + c
    p_exacto = min(1., 2 * sum(comb(discordantes, j) for j in range(min(b, c) + 1)) / 2**discordantes)

    p1, p2 = (a + b) / n, (a + c) / n
    l1, u1 = metricas["dqn_elegido"]["total"]["ic95_wilson"]
    l2, u2 = metricas["convencional"]["total"]["ic95_wilson"]
    producto = a * d - b * c
    denom = sqrt((a + b) * (c + d) * (a + c) * (b + d))
    # Newcombe, método 10. Se corrige por continuidad la asociación positiva.
    numerador = max(producto - n / 2, 0) if producto > 0 else producto
    correlacion = numerador / denom if denom else 0.
    x, y = p1 - l1, u2 - p2
    inferior = dif - sqrt(x*x + y*y - 2*correlacion*x*y)
    x, y = u1 - p1, p2 - l2
    superior = dif + sqrt(x*x + y*y - 2*correlacion*x*y)

    comunes = [s for s in dqn if dqn[s]["exito"] == convencional[s]["exito"] == "True"]
    fracciones, operacion = resultados_absolutos(dqn, convencional, metricas)
    matriz = filas_tex((("Éxito", a, b), ("Fallo", c, d)))
    macros = {
        "drlFilasSemillas": "\n" + "\n".join(filas_semillas) + "\n",
        "drlDiferenciaExito": f"{100*dif:.2f}",
        "drlIntervaloExito": rf"[{100*inferior:.2f}\,;\,{100*superior:.2f}]",
        "drlMcNemar": f"{p_exacto:.2f}",
        "drlFilasExito": fracciones,
        "drlFilasOperacion": operacion,
        "drlFilasPares": matriz,
        "drlExitosComunes": str(len(comunes)),
        "drlFilasDiferencias": resultados_pareados(dqn, convencional, comunes),
        "drlFilasInferencia": cotejo_inferencia(estudio, dqn),
    }
    with (destino / "resumen_experimental.tex").open("w", encoding="utf-8") as salida:
        salida.write("% Exportado de los registros experimentales M26.\n")
        salida.writelines(f"\\newcommand{{\\{nombre}}}{{{valor.replace('.', '{,}')}}}\n"
                          for nombre, valor in macros.items())


def decisiones_brazo(estudio):
    brazo = estudio / "brazo"
    cronograma = json.loads((brazo / "escena.json").read_text(encoding="utf-8"))["fase_y_tiempos_s"]
    resumen = json.loads((brazo / "resumen_brazo.json").read_text(encoding="utf-8"))
    with (brazo / "decisiones_brazo.jsonl").open(encoding="utf-8") as entrada:
        decisiones = [json.loads(linea) for linea in entrada if linea.strip()]
    if len(decisiones) != resumen["decisiones_dqn"] or not decisiones:
        raise ValueError("El número de decisiones no coincide con el resumen del brazo.")

    fases = [cronograma[nombre] for nombre in FASES_BRAZO]
    if (any(not 0 <= inicio < fin or not isfinite(fin) for inicio, fin in fases)
            or any(not isclose(anterior[1], siguiente[0], abs_tol=1e-9)
                   for anterior, siguiente in zip(fases, fases[1:]))
            or not isclose(fases[-1][1], resumen["duracion_s"], abs_tol=1e-9)):
        raise ValueError("Las fases no concuerdan con la cronología del brazo.")
    sellos = [d["t_s"] for d in decisiones]
    if any(t >= siguiente for t, siguiente in zip(sellos, sellos[1:])):
        raise ValueError("Los tiempos de decisión no son estrictamente crecientes.")

    visitadas = set()
    for k, decision in enumerate(decisiones, 1):
        fase, elegida, t = (decision[campo] for campo in ("fase", "accion", "t_s"))
        if type(fase) is not int or not 0 <= fase < len(FASES_BRAZO) - 2:
            raise ValueError(f"Fase fuera del dominio DQN en la decisión {k}.")
        inicio, fin = fases[fase + 1]
        if not inicio - 1e-9 <= t < fin:
            raise ValueError(f"El sello de la decisión {k} no cae en su fase.")
        valores, permisos = decision["q_valor"], decision["admisibles"]
        if (len(valores) != len(DIRECCIONES) or len(permisos) != len(DIRECCIONES)
                or not all(map(isfinite, valores)) or any(type(m) is not bool for m in permisos)):
            raise ValueError(f"Q o máscara inválidos en la decisión {k}.")
        admisibles = [i for i, permiso in enumerate(permisos) if permiso]
        if not admisibles or elegida != max(admisibles, key=valores.__getitem__):
            raise ValueError(f"La decisión {k} difiere del máximo Q admisible.")
        visitadas.add(fase)
    if visitadas != set(range(len(FASES_BRAZO) - 2)):
        raise ValueError("El registro no cubre las seis fases DQN.")

    muestras = leer(brazo / "traza_brazo.csv")
    cotejadas = set()
    for muestra in muestras:
        indice = bisect_right(sellos, float(muestra["t_s"])) - 1
        mismo_tramo = indice >= 0 and decisiones[indice]["fase"] == int(muestra["fase"])
        accion = decisiones[indice]["accion"] if mismo_tramo else -1
        valores = decisiones[indice]["q_valor"] if mismo_tramo else [""] * len(DIRECCIONES)
        observados = [muestra[f"qval_{i}"] for i in range(1, len(DIRECCIONES) + 1)]
        if mismo_tramo:
            observados = list(map(float, observados))
            cotejadas.add(indice)
        if int(muestra["accion"]) != accion or observados != valores:
            raise ValueError(f"La traza de Simscape difiere en t={muestra['t_s']} s.")
    if len(cotejadas) != len(decisiones) or len(muestras) != resumen["muestras"]:
        raise ValueError("La traza de Simscape no cubre todas las decisiones y muestras.")
    return decisiones, fases


def decision_brazo(decisiones, destino):
    # Primer caso nominal en el que el mayor Q se veta y cambia de eje.
    fila = next(f for f in decisiones if f["fase"] == 0 and not f["admisibles"][
        max(range(len(f["q_valor"])), key=f["q_valor"].__getitem__)])
    valores, admisibles = fila["q_valor"], fila["admisibles"]
    elegida = max((i for i, valido in enumerate(admisibles) if valido), key=valores.__getitem__)
    if elegida != fila["accion"]:
        raise ValueError("La acción de la traza no coincide con el máximo admisible.")
    guardar(destino / "decision_brazo.csv", ("i", "q", "permiso", "elegida"),
            [(i, f"{q:.7f}", int(m), int(i == elegida))
             for i, (q, m) in enumerate(zip(valores, admisibles, strict=True))])


def traza_brazo(decisiones, fases, destino):
    filas = []
    columnas = []
    margenes_por_fase = [[] for _ in fases[1:-1]]
    for k, decision in enumerate(decisiones, 1):
        valores = decision["q_valor"]
        elegida = decision["accion"]
        restantes = [q for i, (q, permiso) in enumerate(zip(valores, decision["admisibles"], strict=True))
                     if permiso and i != elegida]
        if restantes:
            margenes_por_fase[decision["fase"]].append(valores[elegida] - max(restantes))
        maximo = max(range(len(DIRECCIONES)), key=valores.__getitem__)
        estados = []
        for i, permiso in enumerate(decision["admisibles"]):
            # 0: vetada, 1: admisible, 2: elegida, 3: máximo bruto vetado.
            estado = 2 if i == decision["accion"] else int(permiso)
            estados.append(3 if not permiso and i == maximo else estado)
        filas.append((k, f"{decision['t_s']:.10f}", decision["fase"],
                      *(f"{q:.10f}" for q in valores), *estados))
        celdas = ",".join(f"{q:.2f}/{estado}" for q, estado in zip(valores, estados, strict=True))
        columnas.append(f"\\drlColumnaBrazo{{{k}}}{{{decision['t_s']:.2f}}}{{{celdas}}}\n")
    guardar(destino / "q_maniobra.csv",
            ("k", "t", "fase", *(f"q{i}" for i in range(len(DIRECCIONES))),
             *(f"e{i}" for i in range(len(DIRECCIONES)))), filas)

    with (destino / "matriz_decisiones_brazo.tex").open("w", encoding="utf-8") as salida:
        salida.write("% Exportado de decisiones_brazo.jsonl. Regenerar con exportar_graficas_tex.py.\n")
        salida.writelines(columnas)

    fronteras = ",".join(f"{inicio:.10g}" for inicio, _ in fases[1:])
    fin = fases[-1][1]
    margenes = [valor for tramo in margenes_por_fase for valor in tramo]
    minimos = r"\or ".join(numero_tex(min(tramo), 3) if tramo else "--" for tramo in margenes_por_fase)
    (destino / "cronograma_brazo.tex").write_text(
        "% Exportado de escena.json. Regenerar con exportar_graficas_tex.py.\n"
        f"\\def\\drlFronterasBrazo{{{fronteras}}}\n"
        f"\\def\\drlLimiteBrazo{{{fin:.10g}}}\n"
        f"\\def\\drlMargenFase#1{{\\ifcase#1 {minimos}\\fi}}\n"
        f"\\def\\drlMargenMin{{{numero_tex(min(margenes), 3) if margenes else '--'}}}\n"
        f"\\def\\drlMargenMediana{{{numero_tex(median(margenes), 3) if margenes else '--'}}}\n",
        encoding="utf-8")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("estudio", type=Path)
    cli.add_argument("destino", type=Path)
    args = cli.parse_args()
    metricas = json.loads((args.estudio / "metricas_dqn_m26.json").read_text(encoding="utf-8"))
    args.destino.mkdir(parents=True, exist_ok=True)
    entrenamiento(args.estudio, args.destino, metricas["semillas_optimizador"], metricas["episodios_por_red"])
    contraste(args.estudio, args.destino, metricas)
    resumen_experimental(args.estudio, args.destino, metricas)
    decisiones, fases = decisiones_brazo(args.estudio)
    decision_brazo(decisiones, args.destino)
    traza_brazo(decisiones, fases, args.destino)
