"""Balance eléctrico y verificación de control sobre resultados del AETHER-M07-R07."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np


MODELO = Path(__file__).resolve().parent
RAIZ = MODELO.parents[2]
ESTUDIO = RAIZ / "control cinematica dinamica" / "estudios" / "fase8"
R07 = RAIZ / "build" / "retencion_r07"
JUNTAS = tuple(f"J{i}" for i in range(1, 7))
CASOS = ("nominal", "par_externo_j2", "orientacion")


def leer_json(ruta):
    return json.loads(ruta.read_text(encoding="utf-8"))


def leer_csv(ruta):
    return np.genfromtxt(ruta, delimiter=",", names=True, encoding="utf-8")


def guardar_csv(ruta, encabezado, datos):
    with ruta.open("w", encoding="utf-8", newline="") as archivo:
        escritor = csv.writer(archivo)
        escritor.writerow(encabezado)
        escritor.writerows(datos)


def potencia_actuador(par, velocidad, actuador, perdidas):
    mecanica = par * velocidad
    corriente_eq = par * actuador["corriente_nominal_catalogo_A"] / actuador["par_nominal_Nm"]
    cobre = actuador["coef_perdida_W_A2"] * corriente_eq**2
    intercambio = np.where(
        mecanica >= 0, mecanica / perdidas["rendimiento_motriz"],
        mecanica * perdidas["rendimiento_regenerativo"],
    )
    return mecanica, cobre, intercambio + cobre + perdidas["vacio_canal_W"]


def bateria(potencia, parametros):
    potencia = np.maximum(potencia, 0) / parametros["rendimiento_cccc"]
    tension = parametros["voc_min_V"]
    resistencia = parametros["resistencia_paquete_y_cable_ohm"]
    discriminante = tension**2 - 4 * resistencia * potencia
    if np.any(discriminante < 0):
        raise ValueError("La fuente propuesta carece de un punto estable para la demanda.")
    corriente = 2 * potencia / (tension + np.sqrt(discriminante))
    return corriente, tension - resistencia * corriente


def frenos_brazo(datos, bus):
    return {
        junta: {
            "I_frio_A": bus / freno["resistencia_20C_ohm"],
            "I_caliente_A": freno["corriente_pulso_caliente_A"] * bus / freno["tension_liberacion_V"],
            "I_min_A": freno["amp_espiras_estimadas_necesarias"] / freno["espiras"],
            "W_mantenimiento": freno["potencia_retencion_pwm_W"],
            "pulso_s": freno["pulso_liberacion_propuesto_s"],
            "retardo_s": freno["retraso_s"],
            "rampa_s": freno["rampa_s"],
        }
        for junta, freno in datos.items()
    }


def ensayos_control(t, q_ref, v_ref, a_ref, par_id, externo, control, periodo, factor_inercia):
    """Planta diagonal de sensibilidad con carga nominal reproducida desde R07."""
    inercia = np.array(control["inercia_max_kg_m2"])
    limite = np.array(control["limites_Nm"])
    kp = np.array(control["Kp_Nm_rad"])
    kd = np.array(control["Kd_Nm_s_rad"])
    tiempos = np.arange(t[0], t[-1], periodo)
    tiempos = np.append(tiempos, t[-1])

    def remuestrear(x):
        return np.column_stack([np.interp(tiempos, t, x[:, i]) for i in range(len(JUNTAS))])

    ref, vel, acel, par, perturbacion = map(remuestrear, (q_ref, v_ref, a_ref, par_id, externo))
    carga = par - acel * inercia
    resultados = {}
    for nombre, feedforward, factor in (
        ("pd", np.zeros_like(par), 1.0),
        ("pd_ff", par, 1.0),
        ("pd_ff_inercia", par, factor_inercia),
    ):
        q = np.empty_like(ref)
        q[0], v = ref[0], vel[0].copy()
        saturadas = 0
        for i, dt in enumerate(np.diff(tiempos)):
            orden = kp * (ref[i] - q[i]) + kd * (vel[i] - v) + feedforward[i]
            aplicado = np.clip(orden, -limite, limite)
            saturadas += int(np.any(aplicado != orden))
            aceleracion = (aplicado - carga[i] + perturbacion[i]) / (inercia * factor)
            q[i + 1] = q[i] + dt * v + 0.5 * dt**2 * aceleracion
            v += dt * aceleracion
        error = np.rad2deg(q - ref)
        resultados[nombre] = {
            "rms_deg": np.sqrt(np.mean(error**2, axis=0)).tolist(),
            "max_deg": np.max(np.abs(error), axis=0).tolist(),
            "pasos_saturados": saturadas,
        }
    return resultados


def verificar_supervisor(p, liberacion_brazo_s):
    """Modelo de estados. La salida física de frenos tiene permiso cableado dedicado."""
    dt = p["control"]["dt_supervision_s"]
    timeout = p["control"]["timeout_can_s"]
    plazo = p["pre_carga"]["plazo_s"]
    rc = p["pre_carga"]["capacidad_bus_F"] * p["pre_carga"]["resistencia_ohm"]
    umbral = p["pre_carga"]["fraccion_tension"]
    filas, resumen = [], {}
    casos = (
        "nominal", "corte_energia", "perdida_can", "freno_sin_confirmar",
        "precarga_fallida", "pestillo_abierto", "sin_par_sosten", "perdida_realimentacion",
        "rearme_despues_del_corte",
    )
    for caso in casos:
        estado, inicio, habilitacion, liberacion = "SEGURO", 0.0, None, None
        fallo, primer_fallo, ultima_orden = None, None, -math.inf
        permiso_alguna_vez = False
        for i in range(round(4 / dt) + 1):
            t = i * dt
            reinicio = i == round(0.1 / dt) or (
                caso == "rearme_despues_del_corte" and i == round(2.4 / dt)
            )
            energia = caso not in ("corte_energia", "rearme_despues_del_corte") or not 1.5 <= t < 2.2
            can = caso != "perdida_can" or not 1.5 <= t < 2.2
            if can:
                ultima_orden = t
            enlace = t - ultima_orden < timeout - dt / 100
            enclavada = caso != "pestillo_abierto"
            tension_fraccion = 1 - math.exp(-max(0, t - inicio) / rc)
            if caso == "precarga_fallida":
                tension_fraccion = 0.0
            par_sosten = habilitacion is not None and t - habilitacion >= 0.020 and caso != "sin_par_sosten"
            confirmar = (
                liberacion is not None and t - liberacion >= liberacion_brazo_s
                and caso != "freno_sin_confirmar"
                and (caso != "perdida_realimentacion" or t < 1.5)
            )
            if estado != "SEGURO" and not energia:
                fallo = (t, "energia")
            elif estado != "SEGURO" and not enlace:
                fallo = (t, "can")
            elif estado == "PRECARGA" and t - inicio >= plazo and tension_fraccion < umbral:
                fallo = (t, "precarga")
            elif estado == "COMPROBACION" and t - habilitacion >= 0.070 and not (par_sosten and enclavada):
                fallo = (t, "pestillo" if not enclavada else "par_sosten")
            elif estado == "LIBERACION" and not confirmar and t - liberacion >= liberacion_brazo_s + 0.05:
                fallo = (t, "freno")
            elif estado == "OPERATIVO" and not (confirmar and par_sosten and enclavada):
                fallo = (t, "realimentacion")
            if estado == "SEGURO" and reinicio and energia and enlace:
                fallo = None
                estado, inicio = "PRECARGA", t
                habilitacion, liberacion = None, None
            if fallo:
                primer_fallo = primer_fallo or fallo
                estado = "SEGURO"
            elif estado == "PRECARGA" and tension_fraccion >= umbral:
                estado, habilitacion = "COMPROBACION", t
            elif estado == "COMPROBACION" and par_sosten and enclavada:
                estado, liberacion = "LIBERACION", t
            elif estado == "LIBERACION" and confirmar:
                estado = "OPERATIVO"
            salida_freno = energia and par_sosten and enclavada and estado in ("LIBERACION", "OPERATIVO")
            permiso = energia and enlace and confirmar and enclavada and estado == "OPERATIVO"
            assert not permiso or salida_freno
            if caso in ("pestillo_abierto", "sin_par_sosten") or not energia:
                assert not salida_freno
            permiso_alguna_vez |= permiso
            filas.append((caso, t, estado, int(energia), int(enlace), int(salida_freno), int(permiso)))
        resumen[caso] = {
            "permiso_durante_ensayo": permiso_alguna_vez, "permiso_final": permiso,
            "fallo_s": primer_fallo[0] if primer_fallo else None,
            "causa": primer_fallo[1] if primer_fallo else None,
        }

    assert resumen["nominal"]["permiso_final"]
    assert resumen["rearme_despues_del_corte"]["causa"] == "energia"
    assert resumen["rearme_despues_del_corte"]["permiso_final"]
    for caso, causa in (
        ("corte_energia", "energia"), ("perdida_can", "can"),
        ("freno_sin_confirmar", "freno"), ("precarga_fallida", "precarga"),
        ("pestillo_abierto", "pestillo"), ("sin_par_sosten", "par_sosten"),
        ("perdida_realimentacion", "realimentacion"),
    ):
        assert resumen[caso]["causa"] == causa and not resumen[caso]["permiso_final"]
    for caso in ("freno_sin_confirmar", "precarga_fallida", "pestillo_abierto", "sin_par_sosten"):
        assert not resumen[caso]["permiso_durante_ensayo"]
    assert abs(resumen["corte_energia"]["fallo_s"] - 1.5) <= dt
    assert abs(resumen["perdida_can"]["fallo_s"] - (1.5 + timeout)) <= dt * 1.01
    return filas, resumen


def evaluar(entrada, destino, p):
    control = leer_json(entrada / "control_r07.json")
    hashes = {}
    for archivo, clave in (("AETHER-R07.FCStd", "sha256_cad"), ("urdf/aether_r07.urdf", "sha256_urdf")):
        with (entrada / archivo).open("rb") as fuente:
            hashes[clave] = hashlib.file_digest(fuente, "sha256").hexdigest()
        if hashes[clave] != control[clave]:
            raise ValueError(f"Regenere las trazas de control para la revisión de {archivo}.")
    if control["revision"] != p["revision"]:
        raise ValueError("La identificación del modelo y de las trazas debe coincidir.")
    with (entrada / "seleccion_r07.csv").open(encoding="utf-8") as archivo:
        seleccion = {fila["canal"]: fila for fila in csv.DictReader(archivo)}
    motores = {
        canal: next(datos for referencia, datos in p["actuadores"].items()
                    if referencia in seleccion[canal]["referencia"])
        for canal in (*JUNTAS, "OG_I", "OG_D")
    }

    fuente = p["alimentacion"]
    bus = fuente["bus_V"]
    aux = p["auxiliares"]
    potencia_aux = aux["lidar_regimen_W"] + aux["camara_5V_W"] / aux["rendimiento_5V"]
    potencia_aux += aux["control_y_comunicaciones_W"]
    bobinas = frenos_brazo(leer_json(entrada / "frenos_r07.json"), bus)
    potencia_freno_brazo = sum(f["W_mantenimiento"] for f in bobinas.values())
    tren = leer_json(entrada / "frenos_orugas_r07.json")
    potencia_freno_base = 2 * tren["potencia_nominal_W"]
    reposo = len(motores) * p["perdidas"]["vacio_canal_W"]
    envolventes = {
        "reposo": potencia_aux + reposo,
        "liberacion_brazo_frio": potencia_aux + reposo + bus * sum(f["I_frio_A"] for f in bobinas.values()),
        "liberacion_brazo_caliente": potencia_aux + reposo + bus * sum(f["I_caliente_A"] for f in bobinas.values()),
        "pinza_bloqueo_y_desbloqueo": potencia_aux + reposo + potencia_freno_brazo
        + bus * aux["pinza_corriente_bloqueo_A"] + aux["pestillo_W"],
        "arranque_auxiliares": potencia_aux - aux["lidar_regimen_W"] + aux["lidar_arranque_W"],
    }
    potencia_orugas = 0
    for canal in ("OG_I", "OG_D"):
        par = float(seleccion[canal]["par_diseño_Nm"])
        velocidad = float(seleccion[canal]["rpm_pico"]) * math.tau / 60
        _, _, entrada_motor = potencia_actuador(par, velocidad, motores[canal], p["perdidas"])
        potencia_orugas += float(entrada_motor) - p["perdidas"]["vacio_canal_W"]
    envolventes["transito_envolvente"] = potencia_aux + reposo + potencia_freno_base + potencia_orugas

    def matriz(traza, prefijo, unidad):
        return np.column_stack([traza[f"{prefijo}{i}_{unidad}"] for i in range(1, 7)])

    resultados = {}
    for caso in CASOS:
        traza = leer_csv(entrada / f"control_{caso}_r07.csv")
        t = traza["t_s"]
        if not np.all(np.isfinite(np.array(traza.tolist()))) or not np.all(np.diff(t) > 0):
            raise ValueError(f"Traza incorrecta para {caso}.")
        par, v = matriz(traza, "par_aplicado", "Nm"), matriz(traza, "qd", "rad_s")
        balances = [
            potencia_actuador(par[:, i], v[:, i], motores[j], p["perdidas"])
            for i, j in enumerate(JUNTAS)
        ]
        mecanica, cobre, entradas = map(np.column_stack, zip(*balances))
        bruto = np.sum(entradas, axis=1) + potencia_aux + potencia_freno_brazo
        bruto += reposo - len(JUNTAS) * p["perdidas"]["vacio_canal_W"]
        demanda = np.maximum(bruto, 0)
        disipacion = np.maximum(-bruto, 0)
        corriente_bat, tension_bat = bateria(demanda, fuente)
        par_id = matriz(traza, "par_id", "Nm")
        externo = np.zeros_like(par_id)
        if caso == "par_externo_j2":
            inicio, subida, tramo, fin = control["transiciones_par_externo_s"]
            externo[:, 1] = np.interp(t, [inicio, subida, tramo, fin], [0, -2, -2, 0])
        resultados[caso] = {
            "duracion_s": float(t[-1] - t[0]),
            "pico_bus_W": float(np.max(demanda)),
            "energia_bus_Wh": float(np.trapz(demanda, t) / 3600),
            "regen_actuadores_pico_W": float(np.max(np.sum(np.maximum(-entradas, 0), axis=1))),
            "disipacion_bus_pico_W": float(np.max(disipacion)),
            "tension_bateria_min_V": float(np.min(tension_bat)),
            "control_diagonal": ensayos_control(
                t, matriz(traza, "ref_q", "rad"), matriz(traza, "ref_qd", "rad_s"),
                matriz(traza, "ref_qdd", "rad_s2"), par_id, externo, control,
                p["control"]["periodo_s"], p["control"]["factor_inercia_perturbada"],
            ),
        }
        encabezado = ["t_s", "bus_W", "frenos_W", "aux_y_orugas_reposo_W", "bateria_A", "bateria_V", "disipacion_W"]
        for prefijo in ("mecanica", "perdidas_eq", "entrada"):
            encabezado.extend(f"{prefijo}_{j}_W" for j in JUNTAS)
        estacionario = potencia_aux + 2 * p["perdidas"]["vacio_canal_W"]
        guardar_csv(destino / f"balance_{caso}.csv", encabezado, np.column_stack((
            t, demanda, np.full_like(t, potencia_freno_brazo), np.full_like(t, estacionario),
            corriente_bat, tension_bat, disipacion, mecanica, cobre, entradas,
        )))
        np.testing.assert_allclose(demanda - disipacion, np.sum(entradas, axis=1) + potencia_freno_brazo + estacionario)
        np.testing.assert_allclose(corriente_bat * tension_bat, demanda / fuente["rendimiento_cccc"])

    # La cota admite máximos simultáneos de cada oruga. El pulso de frenos de brazo
    # ocurre con base inmóvil y los frenos de oruga aplicados.
    envolventes["brazo_mayor_traza"] = max(c["pico_bus_W"] for c in resultados.values())
    potencia_diseno = fuente["factor_reserva_electrica"] * max(envolventes.values())
    corriente_bat, tension_bat = bateria(potencia_diseno, fuente)
    entrada_min = fuente["entrada_min_V"]
    resistencia_limite = (
        (fuente["voc_min_V"] - entrada_min) * entrada_min
        * fuente["rendimiento_cccc"] / potencia_diseno
    )
    red = p["red"]
    tasa_red = len(motores) * red["tramas_por_ciclo_y_nodo"] * red["bits_cota_trama"] / p["control"]["periodo_s"]
    ocupacion = (tasa_red + red["reserva_bit_s"]) / red["tasa_CAN_bit_s"]
    filas, supervisor = verificar_supervisor(p, max(f["pulso_s"] for f in bobinas.values()))
    guardar_csv(destino / "supervision.csv", ("caso", "t_s", "estado", "energia", "can_valido", "liberar_freno", "permiso"), filas)
    rc = p["pre_carga"]
    energia_bateria = fuente["voc_nom_V"] * fuente["capacidad_ejemplo_Ah"] * fuente["fraccion_energia_util"]
    margen_bobinas = min(f["I_caliente_A"] / f["I_min_A"] for f in bobinas.values())
    salida = {
        "revision": p["revision"], **hashes, "bus_V": bus, "frenos": bobinas,
        "envolventes_W": envolventes, "casos": resultados,
        "dimensionamiento": {
            "potencia_bus_diseno_W": potencia_diseno,
            "corriente_bus_diseno_A": potencia_diseno / bus,
            "corriente_bateria_diseno_A": float(corriente_bat),
            "tension_bateria_diseno_V": float(tension_bat),
            "resistencia_limite_fuente_ohm": resistencia_limite,
            "margen_ampere_espiras_caliente_min": margen_bobinas,
            "bateria_ejemplo_Wh_utiles": energia_bateria,
            "transito_cota_autonomia_min": 60 * energia_bateria * fuente["rendimiento_cccc"] / envolventes["transito_envolvente"],
            "precarga_s": -rc["resistencia_ohm"] * rc["capacidad_bus_F"] * math.log1p(-rc["fraccion_tension"]),
            "precarga_I_inicial_A": bus / rc["resistencia_ohm"],
            "precarga_energia_final_J": 0.5 * rc["capacidad_bus_F"] * bus**2,
            "precarga_R_pico_W": bus**2 / rc["resistencia_ohm"],
            "ocupacion_CAN_fraccion": ocupacion,
        },
        "verificaciones": {
            "tension_entrada_diseno": bool(tension_bat >= fuente["entrada_min_V"]),
            "margen_ampere_espiras_con_24V": margen_bobinas >= 1.0,
            "presupuesto_CAN": ocupacion <= red["fraccion_max_referencia"],
            "precarga_dentro_de_plazo": -rc["resistencia_ohm"] * rc["capacidad_bus_F"] * math.log1p(-rc["fraccion_tension"]) < rc["plazo_s"],
        },
        "supervisor": supervisor,
    }
    (destino / "resumen_electromecanico.json").write_text(json.dumps(salida, indent=2) + "\n", encoding="utf-8")
    return salida


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--entrada", type=Path, default=R07)
    cli.add_argument("--destino", type=Path, default=ESTUDIO)
    cli.add_argument("--parametros", type=Path, default=MODELO / "parametros_r07.json")
    args = cli.parse_args()
    args.destino.mkdir(parents=True, exist_ok=True)
    balance = evaluar(args.entrada, args.destino, leer_json(args.parametros))
    print(json.dumps(balance["dimensionamiento"], indent=2))
    print(json.dumps(balance["verificaciones"], indent=2))
