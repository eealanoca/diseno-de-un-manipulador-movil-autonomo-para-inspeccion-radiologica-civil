"""Coteja las consignas DDS, los estados del detector y el regreso M17."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from sensor import RespuestaGamma


def cargar(carpeta, archivo):
    with (carpeta / archivo).open(newline="", encoding="utf-8") as origen:
        return list(csv.DictReader(origen))


def numerica(filas, campo):
    return np.array([float(fila[campo]) if fila[campo] else np.nan
                     for fila in filas])


def comprobar_respuesta(config):
    """Contrasta un escalón de factor diez y un estímulo fuera de rango."""
    sonda = RespuestaGamma(config)
    tasa_alta = .1 * sonda.maximo
    tasa_baja = tasa_alta / 10.
    sonda.actualizar(0., tasa_baja / sonda.factor)
    sonda.actualizar(.2, tasa_alta / sonda.factor)
    sonda.actualizar(.2+sonda.t90_s, tasa_alta / sonda.factor)
    esperada = tasa_baja + .9*(tasa_alta-tasa_baja)
    assert abs(sonda.valor-esperada) < 1e-9
    sonda.actualizar(.4+sonda.t90_s, 1.3*sonda.maximo/sonda.factor)
    fuera = sonda.actualizar(.4+4.*sonda.t90_s+sonda.periodo_s,
                            1.3*sonda.maximo/sonda.factor)
    assert fuera.estado == "saturado" and fuera.indicador == sonda.maximo
    return {"t90_s_modelado": sonda.t90_s, "escalon_tasa": [tasa_baja, tasa_alta],
            "valor_al_90_por_ciento": esperada, "saturacion_aislada": fuera.indicador}


def verificar(carpeta):
    config = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    equipo = config["instrumento"]
    huella_sdf = hashlib.sha256((carpeta / config["mundo"]).read_bytes()).hexdigest()
    revision = carpeta / "revision_visuales.json"
    if revision.exists():
        assert huella_sdf == json.loads(revision.read_text())["sha256_sdf_final"]
    ros = cargar(carpeta, "registro_ros_m17.csv")
    gaz = cargar(carpeta, "lazo_gazebo.csv")
    assert len(gaz) == len(ros)
    for campo in ("t_s", "x_m", "y_m", "z_m", "yaw_rad", "v_m_s", "w_rad_s", "fase"):
        np.testing.assert_allclose(numerica(ros, campo), numerica(gaz, campo),
                                   rtol=1e-9, atol=1e-9)
    t = numerica(ros, "t_s")
    np.testing.assert_allclose(np.diff(t), config["periodo_control_s"], atol=1e-9)
    xy = np.column_stack([numerica(ros, c) for c in ("x_m", "y_m")])
    recorrido = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    retorno = np.array([r["modo"] == "retorno" for r in ros])
    i_vuelta = np.flatnonzero(retorno)[0]
    error_base = np.linalg.norm(xy[-1]-config["pose_inicial"][:2])
    assert ros[-1]["fase"] == "8" and error_base < .015
    sellos = numerica(ros, "t_lectura_s")
    unicos = np.unique(sellos)
    assert np.all(np.diff(sellos) >= 0.)
    np.testing.assert_allclose(np.diff(unicos), equipo["periodo_s"], atol=1e-9)
    acumulada = numerica(ros, "indicacion_acumulada_parcial_Sv")
    assert np.all(np.diff(acumulada) >= 0.)
    vigente = numerica(ros, "lectura_valida").astype(bool)
    tasa = numerica(ros, "indicacion_Sv_h")
    assert np.all((equipo["minimo"] <= tasa[vigente]) & (tasa[vigente] <= equipo["maximo"]))
    assert np.all(np.isnan(tasa[~vigente]))
    acumuladas_por_equipo = {}
    presupuesto = config["dosis"]["presupuesto_Gy"]
    margen_vuelta = np.inf
    for clave in ros[-1]:
        if clave.startswith("cota_") and clave.endswith("_Gy"):
            equipo_id = clave.removeprefix("cota_").removesuffix("_Gy")
            d = numerica(ros, clave)
            tasa_control = numerica(ros, f"tasa_{equipo_id}_Gy_s")
            tasa_mapa = numerica(ros, f"tasa_mapa_{equipo_id}_Gy_s")
            cota = tasa_mapa.copy()
            if equipo_id == "dosimetro":
                cota[vigente] = np.maximum(tasa_mapa[vigente],
                                          tasa[vigente]/equipo["factor_GySi_a_indicacion"])
            np.testing.assert_allclose(tasa_control, cota, atol=1e-12)
            incremento = np.maximum(tasa_control, np.r_[tasa_control[0], tasa_control[:-1]])
            d_previa = config["dosis"].get("dosis_previa_Gy", {}).get(equipo_id, 0.)
            np.testing.assert_allclose(d, d_previa+np.cumsum(np.diff(t, prepend=0.)*incremento),
                                       atol=1e-12)
            r = numerica(ros, f"retorno_{equipo_id}_Gy")
            acumuladas_por_equipo[equipo_id] = d[-1]
            assert d[-1] <= presupuesto.get(equipo_id, presupuesto["general"]), equipo_id
            margen_vuelta = min(margen_vuelta, np.min(r[retorno]-(d[-1]-d[retorno])))
    assert margen_vuelta >= -1e-9
    confirmacion = [float(r["t_s"]) for r in ros if r["inspeccion_confirmada"] == "True"]
    resultados = {
        "caso": carpeta.name, "consignas": len(ros), "muestras_sensor": len(unicos),
        "sha256_sdf": huella_sdf,
        "comprobacion_respuesta_aislada": comprobar_respuesta(equipo),
        "tiempo_s": t[-1], "retorno_mm": 1000*error_base, "distancia_total_m": recorrido[-1],
        "distancia_ida_m": recorrido[i_vuelta], "regreso_s": t[i_vuelta],
        "confirmacion_s": confirmacion[0] if confirmacion else None,
        "tasa_indicada_pico_Sv_h": np.nanmax(tasa),
        "tasa_entrada_pico_Sv_h": np.max(numerica(ros,"referencia_instrumento_Sv_h")),
        "indicacion_acumulada_parcial_Sv": acumulada[-1],
        "dosis_por_equipo_Gy": acumuladas_por_equipo,
        "margen_minimo_reserva_Gy": margen_vuelta,
    }
    inyeccion = equipo["perdida_desde_s"]
    if inyeccion is None:
        assert vigente.all() and confirmacion
        assert all(r["origen_dosimetria"] == "instrumento_mapa" for r in ros)
    else:
        i_iny = np.flatnonzero(t >= inyeccion-1e-9)[0]
        i_fallo = np.flatnonzero(~vigente)[0]
        fallo = ros[i_fallo]
        assert float(ros[i_iny]["v_medida_m_s"]) > .1 and ros[i_iny]["modo"] == "avance"
        assert not vigente[i_fallo:].any() and not confirmacion
        assert unicos.max() < inyeccion
        assert all(r["origen_dosimetria"] == "mapa_retirada" for r in ros[i_fallo:])
        assert all(r["estado_lectura"] == "vencido" for r in ros[i_fallo:])
        assert fallo["fase"] == "7" and float(fallo["v_m_s"]) == float(fallo["w_rad_s"]) == 0.
        assert 0 <= t[i_fallo]-inyeccion <= equipo["caducidad_s"] + config["periodo_control_s"] + 1e-9
        resultados.update({
            "inyeccion_s": t[i_iny], "velocidad_inyeccion_m_s": float(ros[i_iny]["v_medida_m_s"]),
            "ultima_lectura_s": unicos.max(), "deteccion_s": t[i_fallo],
            "edad_al_detectar_s": float(fallo["edad_lectura_s"]),
            "avance_sin_paquetes_m": recorrido[i_fallo]-recorrido[i_iny],
            "inicio_orden_retirada_s": t[i_fallo+1], "pose_deteccion_m": xy[i_fallo].tolist(),
            "dosis_camara_al_detectar_Gy": float(fallo["cota_camara_Gy"]),
            "reserva_camara_al_detectar_Gy": float(fallo["retorno_camara_Gy"]),
        })
    return resultados


if __name__ == "__main__":
    argumentos = argparse.ArgumentParser(description=__doc__)
    argumentos.add_argument("caso", nargs="+", type=Path)
    args = argumentos.parse_args()
    print(json.dumps([verificar(caso) for caso in args.caso], ensure_ascii=False, indent=2,
                     default=lambda valor: valor.item()))
