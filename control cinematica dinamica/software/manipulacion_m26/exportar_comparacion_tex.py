"""Exporta las tablas del contraste cartesiano desde los registros numéricos."""

from argparse import ArgumentParser
import json
from pathlib import Path


METODOS = {"dqn": "DQN clásico", "doble_dqn": "Double DQN", "regla_cartesiana": "Regla cartesiana"}
FASES = {
    "aproximar": "Aproximación",
    "bajar_agarre": "Bajada al agarre",
    "levantar": "Levantamiento",
    "trasladar": "Traslado",
    "bajar_deposito": "Bajada al depósito",
    "retirar": "Retirada",
}


def leer(archivo):
    return json.loads(archivo.read_text(encoding="utf-8"))


def numero(valor, decimales=2):
    if valor is None:
        return "--"
    return f"{valor:,.{decimales}f}".replace(",", r"\,").replace(".", ",")


def intervalo(extremos, escala=1):
    return "[" + "; ".join(numero(valor * escala) for valor in extremos) + "]"


def par(numerador, denominador, porcentaje=False):
    conteo = f"{numerador}/{denominador}"
    if not porcentaje or not denominador:
        return conteo
    return rf"{conteo} ({numero(numerador * 100 / denominador)}~\%)"


def comando(nombre, contenido):
    return "\\newcommand{\\drlComparacion" + nombre + "}{" + contenido + "}\n"


def tabla(nombre, filas):
    return comando(nombre, "%\n" + "".join(" & ".join(fila) + " \\\\\n" for fila in filas))


def resumir_intervalos(estadisticos, campos, escala=1, decimales=2):
    return " / ".join(numero(estadisticos[c] * escala, decimales)
                      if estadisticos[c] is not None else "--" for c in campos)


def exportar(origen):
    entrenamiento = leer(origen / "protocolo_entrenamiento.json")
    evaluacion = leer(origen / "comparacion_politicas.json")
    informes = evaluacion["resumen_por_metodo"]
    totales = {m: informes[m]["total"] for m in METODOS}
    modelos_elegidos = evaluacion["redes_elegidas_validacion"]
    modelos = {m: next(r for r in entrenamiento["modelos"]
                       if r["metodo"] == m and r["semilla_red"] == s)
               for m, s in modelos_elegidos.items()}
    presupuesto = entrenamiento["presupuesto_pasos_por_modelo"]
    cortes = entrenamiento["pasos_instantaneas"]
    semillas = ", ".join(str(s) for s in entrenamiento["semillas_entrenamiento"])
    val_inicio, val_fin = entrenamiento["semillas_validacion"]
    test_inicio, test_fin = evaluacion["metadatos"]["semillas_casos"]
    filas_protocolo = [
        ("Ajuste emparejado", f"{numero(presupuesto, 0)} transiciones por red. Semillas {semillas}. "
         "Inicialización emparejada y el mismo generador de casos por semilla. El corte final puede truncar el último episodio."),
        ("Actualizaciones", f"{numero(entrenamiento['modelos'][0]['actualizaciones'], 0)} ajustes "
         f"Adam y {entrenamiento['modelos'][0]['actualizaciones'] // entrenamiento['periodo_objetivo_en_gradientes']} "
         "copias de la red objetivo por corrida completa."),
        ("Exploración", rf"$\epsilon_t=\max(0{{,}}06,1-t/{numero(.75 * presupuesto, 0)})$ "
         "con $t$ transiciones previas. La elección exploratoria es uniforme sobre las acciones habilitadas."),
        ("Cortes de validación", f"{numero(cortes[1], 0)} transiciones entre cortes y evaluación inicial. "
         f"{val_fin - val_inicio + 1} casos fijos ({val_inicio}--{val_fin}). "
         "La elección maximiza éxitos y desempata con menos pasos en éxitos, el primer corte y la menor semilla."),
        ("Pesos seleccionados", " y ".join(f"{METODOS[m]} semilla {modelos[m]['semilla_red']} "
         f"({numero(modelos[m]['pasos_registro'], 0)} transiciones)" for m in tuple(METODOS)[:2]) + "."),
        ("Prueba de los tres métodos", f"{test_fin - test_inicio + 1} casos ({test_inicio}--{test_fin}). "
         "Se reutilizaron los casos del estudio inicial y se excluyeron del ajuste y de la selección de esta corrida."),
    ]
    filas_exito = [
        (titulo, *(par(informes[m][condicion]["exitos"], informes[m][condicion]["episodios"],
                       porcentaje=condicion == "total") for m in METODOS))
        for titulo, condicion in (("Transferencia completa", "total"), ("Con obstáculo", "con_interferencia"),
                                  ("Sin obstáculo", "sin_interferencia"))
    ]
    filas_exito.insert(1, (r"IC 95~\% global [\%]",
                          *(intervalo(totales[m]["ic95_wilson"], 100) for m in METODOS)))
    for fase, titulo in FASES.items():
        datos = [totales[m]["fases"][fase] for m in METODOS]
        filas_exito.append((titulo, *(par(r["completadas"], r["alcanzadas"]) for r in datos)))
    filas_exito.extend((titulo, *(str(totales[m]["fallos"][clave]) for m in METODOS))
                       for titulo, clave in (("Término por horizonte", "limite_pasos"),
                                             ("Término sin acción admisible", "sin_acciones_admisibles")))

    filas_pares = []
    for primero, segundo in (("doble_dqn", "dqn"), ("doble_dqn", "regla_cartesiana"), ("dqn", "regla_cartesiana")):
        p = evaluacion["comparaciones_pareadas"][f"{primero}_vs_{segundo}"]["total"]
        primero_corto = METODOS[primero].replace(" clásico", "")
        segundo_corto = METODOS[segundo].replace(" clásico", "").replace("Regla cartesiana", "Regla")
        filas_pares.append((f"{primero_corto} / {segundo_corto}", str(p["solo_primero"]), str(p["solo_segundo"]),
                            f"{numero(p['diferencia_pp'])} {intervalo(p['ic95_exacto_conservador_pp'])}",
                            numero(p["mcnemar_exacto_p"], 3)))

    filas_operacion = []
    for titulo, clave, campos, escala in (
        ("Acciones por éxito, P50 / P95", "pasos_exito", ("mediana", "p95"), 1),
        ("Longitud por éxito, P50 / P95 [m]", "distancia_exito_m", ("mediana", "p95"), 1),
        ("Retorno acumulado medio", "retorno_episodio", ("media",), 1),
        ("Plan reducido, P50 / P95 [ms]", "planificacion_ms", ("mediana", "p95"), 1),
        (r"Una decisión, P50 / P95 [$\mu$s]", "seleccion_us", ("mediana", "p95"), 1),
        ("Holgura al trasladar, mín. / P05 [mm]", "distancia_obstaculo_min_traslado_m",
         ("minimo", "p05"), 1000),
    ):
        filas_operacion.append((titulo, *(resumir_intervalos(
            (informes[m]["con_interferencia"] if escala == 1000 else totales[m])[clave], campos, escala)
            for m in METODOS)))
    for titulo, numerador, denominador in (
        ("Contactos del TCP / segmentos de traslado con caja", "segmentos_contacto_aabb_traslado",
         "segmentos_con_caja_traslado"),
        ("Contactos del TCP / segmentos de las seis fases con caja", "segmentos_contacto_aabb",
         "segmentos_con_caja"),
        ("Éxitos sin contactos del TCP / casos con caja", "exitos_sin_contacto_tcp", "episodios"),
        ("Vetos de avance / segmentos de traslado con caja", "vetos_geometricos_en_ruta",
         "segmentos_con_caja_traslado"),
        ("Visitas repetidas / segmentos de traslado con caja", "visitas_repetidas_traslado",
         "segmentos_con_caja_traslado"),
    ):
        filas_operacion.append((titulo, *(par(informes[m]["con_interferencia"][numerador],
                                              informes[m]["con_interferencia"][denominador]) for m in METODOS)))

    redes = [totales[m] for m in tuple(METODOS)[:2]]
    filas_q = [
        ("Decisiones Q evaluadas", *(numero(r["error_q"]["n_decisiones"], 0) for r in redes)),
        ("Sesgo medio / MAE / RMSE", *(resumir_intervalos(r["error_q"], ("sesgo", "mae", "rmse")) for r in redes)),
        ("Sesgo con igual peso por episodio", *(numero(r["error_q"]["sesgo_medio_por_episodio"]) for r in redes)),
        (r"Sobreestimación, decisiones [\%]",
         *(numero(r["error_q"]["sobreestimaciones"] * 100 / r["error_q"]["n_decisiones"]) for r in redes)),
        ("Sesgo en traslado con caja", *(numero(informes[m]["con_interferencia"]["error_q_por_fase"]["trasladar"]["sesgo"])
                                        for m in tuple(METODOS)[:2])),
        ("Sesgo en episodios fallidos", *(numero(r["error_q_por_desenlace"]["fallo"]["sesgo"]) for r in redes)),
        ("Decisiones con dos o más alternativas", *(numero(r["margen_q_admisible"]["n"], 0) for r in redes)),
        ("Margen Q admisible, P05 / P50", *(resumir_intervalos(r["margen_q_admisible"], ("p05", "mediana"), decimales=3)
                                            for r in redes)),
        (r"Máximo bruto vetado, decisiones [\%]",
         *(numero(r["maximos_q_vetados"] * 100 / r["error_q"]["n_decisiones"]) for r in redes)),
    ]
    filas_semillas = []
    for modelo in sorted(entrenamiento["modelos"], key=lambda r: (r["metodo"] != "dqn", r["semilla_red"])):
        metodo, semilla = modelo["metodo"], modelo["semilla_red"]
        prueba = evaluacion["resumen_por_semilla_red"][metodo][str(semilla)]
        val = modelo["criterio_validacion"]
        filas_semillas.append((METODOS[metodo], f"{semilla}" + ("*" if modelos_elegidos[metodo] == semilla else ""),
                               numero(modelo["pasos_registro"], 0), par(val["exitos"], val["episodios"]),
                               *(par(prueba[c]["exitos"], prueba[c]["episodios"])
                                 for c in ("con_interferencia", "total"))))
    return ("% Datos generados por exportar_comparacion_tex.py.\n" + tabla("Protocolo", filas_protocolo)
            + tabla("Exito", filas_exito) + tabla("Pares", filas_pares) + tabla("Operacion", filas_operacion)
            + tabla("Q", filas_q) + tabla("Semillas", filas_semillas)
            + comando("Total", str(totales["dqn"]["episodios"]))
            + comando("DQNExitos", str(totales["dqn"]["exitos"]))
            + comando("DobleExitos", str(totales["doble_dqn"]["exitos"]))
            + comando("ReglaExitos", str(totales["regla_cartesiana"]["exitos"])))


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("registros", type=Path)
    cli.add_argument("tabla", type=Path)
    args = cli.parse_args()
    args.tabla.write_text(exportar(args.registros), encoding="utf-8")


if __name__ == "__main__":
    main()
