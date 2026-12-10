"""Coteja la conmutación por saturación y la recepción posterior a una caída DDS."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m17"))
from verificar_ros import cargar, numerica


def verificar(carpeta):
    cfg = json.loads((carpeta/"parametros.json").read_text(encoding="utf-8"))
    equipo = cfg["instrumento"]
    caso = cfg["variante"]
    assert caso in {"saturacion", "recuperacion"}
    sdf_hash = sha256((carpeta/cfg["mundo"]).read_bytes()).hexdigest()
    assert sdf_hash == cfg["m18"]["sha256_sdf_ejecucion"]

    ros = cargar(carpeta, "registro_ros_m17.csv")
    gz = cargar(carpeta, "lazo_gazebo.csv")
    assert len(ros) == len(gz)
    for campo in ("t_s","x_m","y_m","z_m","yaw_rad","v_m_s","w_rad_s","fase"):
        np.testing.assert_allclose(numerica(ros,campo), numerica(gz,campo), rtol=1e-9, atol=1e-9)
    t = numerica(ros,"t_s")
    paso = cfg["periodo_control_s"]
    np.testing.assert_allclose(np.diff(t), paso, atol=1e-9)
    validez = numerica(ros,"lectura_valida").astype(bool)
    sellos = numerica(ros,"t_lectura_s")
    assert np.all(np.diff(sellos) >= 0.) and np.all(sellos <= t + 1e-9)
    fases = numerica(ros,"fase").astype(int)
    estados = np.array([fila["estado_lectura"] for fila in ros])
    origen = np.array([fila["origen_dosimetria"] for fila in ros])
    i_fallo = np.flatnonzero(~validez)[0]
    assert fases[i_fallo] == 7
    assert np.count_nonzero(fases == 7) == 1 and np.all(fases[i_fallo+1:-1] == 5)
    assert numerica(ros,"v_m_s")[i_fallo] == numerica(ros,"w_rad_s")[i_fallo] == 0.
    assert all(fila["inspeccion_confirmada"] == "False" for fila in ros)
    assert np.all(origen[:i_fallo] == "instrumento_mapa")
    assert np.all(origen[i_fallo:] == "mapa_retirada")

    xy = np.column_stack([numerica(ros,c) for c in ("x_m","y_m")])
    recorrido = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    final = float(np.linalg.norm(xy[-1]-cfg["pose_inicial"][:2]))
    assert fases[-1] == 8 and final < .015
    lectura = numerica(ros,"indicacion_Sv_h")
    assert np.all(np.isnan(lectura[~validez]))
    assert np.all((lectura[validez] >= equipo["minimo"]) & (lectura[validez] <= equipo["maximo"]))

    i_inicio = np.flatnonzero(t >= (
        equipo["saturacion_desde_s"] if caso == "saturacion" else equipo["perdida_desde_s"]
    )-1e-9)[0]
    v_real = numerica(ros,"v_medida_m_s")
    assert v_real[i_inicio] > .10 and fases[i_inicio] == 1 and i_inicio < i_fallo
    fuentes = np.unique(sellos)
    if caso == "saturacion":
        assert ros[-1]["motivo"] == "retirada_saturacion"
        assert np.all(estados[i_fallo:] == "saturado")
        assert np.all(numerica(ros,"ultima_indicacion_Sv_h")[i_fallo:] == equipo["maximo"])
        assert t[i_fallo]-sellos[i_fallo] < paso + 1e-9
        np.testing.assert_allclose(np.diff(fuentes), equipo["periodo_s"], atol=1e-9)
        i_retorna_senal = None
    else:
        assert ros[-1]["motivo"] == "retirada_lectura_perdida"
        inicio, fin = equipo["perdida_desde_s"], equipo["perdida_hasta_s"]
        assert not np.any((fuentes >= inicio-1e-9) & (fuentes < fin-1e-9))
        i_retorna_senal = np.flatnonzero(validez[i_fallo:])[0] + i_fallo
        assert i_fallo < i_retorna_senal < len(ros)-1
        assert np.all(estados[i_fallo:i_retorna_senal] == "vencido")
        assert np.all(validez[i_retorna_senal:])
        assert t[i_fallo]-sellos[i_fallo] > equipo["caducidad_s"]
        assert t[i_fallo]-sellos[i_fallo] <= equipo["caducidad_s"] + paso + 1e-9
        assert t[i_retorna_senal]-fin < equipo["periodo_s"]+paso+1e-9

    presupuesto = cfg["dosis"]["presupuesto_Gy"]
    dosis_final = {}
    margen_reserva = np.inf
    for clave in ros[-1]:
        if not (clave.startswith("cota_") and clave.endswith("_Gy")):
            continue
        punto = clave[5:-3]
        d = numerica(ros,clave)
        mapa = numerica(ros,f"tasa_mapa_{punto}_Gy_s")
        tasa = numerica(ros,f"tasa_{punto}_Gy_s")
        cota_esperada = mapa.copy()
        if punto == "dosimetro":
            usa = np.flatnonzero(validez & (origen == "instrumento_mapa"))
            cota_esperada[usa] = np.maximum(mapa[usa],lectura[usa]/equipo["factor_GySi_a_indicacion"])
        np.testing.assert_allclose(tasa,cota_esperada,atol=1e-12)
        incremento = np.maximum(tasa,np.r_[tasa[0],tasa[:-1]])
        d_previa = cfg["dosis"].get("dosis_previa_Gy",{}).get(punto,0.)
        np.testing.assert_allclose(d,d_previa+np.cumsum(np.diff(t,prepend=0.)*incremento),atol=1e-12)
        r = numerica(ros,f"retorno_{punto}_Gy")
        dosis_final[punto] = d[-1]
        margen_reserva = min(margen_reserva,float(np.min(r[i_fallo:-1]-(d[-1]-d[i_fallo:-1]))))
        assert 0 <= d[-1] < presupuesto.get(punto,presupuesto["general"])
    assert len(dosis_final) == 9 and margen_reserva >= -1e-9

    recursos = (carpeta/"recursos_m17.time").read_text().split()
    return {
        "caso": caso, "sha256_sdf": sdf_hash,
        "consignas": len(t), "sellos_unicos": len(fuentes),
        "inyeccion_s": t[i_inicio], "deteccion_s": t[i_fallo], "inicio_retirada_s": t[i_fallo+1],
        "sello_al_detectar_s": sellos[i_fallo], "edad_al_detectar_s": t[i_fallo]-sellos[i_fallo],
        "valor_mensaje_al_detectar_Sv_h": numerica(ros,"ultima_indicacion_Sv_h")[i_fallo],
        "recuperacion_lectura_s": None if i_retorna_senal is None else t[i_retorna_senal],
        "sello_recuperado_s": None if i_retorna_senal is None else sellos[i_retorna_senal],
        "ciclos_validos_tras_recuperacion": (0 if i_retorna_senal is None
                                               else int(np.sum(validez[i_retorna_senal:]))),
        "sellos_validos_tras_recuperacion": (0 if i_retorna_senal is None
                                               else len(np.unique(sellos[i_retorna_senal:]))),
        "motivo_final": ros[-1]["motivo"],
        "fin_s": t[-1], "v_inyeccion_m_s": v_real[i_inicio],
        "avance_hasta_deteccion_m": recorrido[i_fallo]-recorrido[i_inicio],
        "distancia_ida_m": recorrido[i_fallo], "distancia_total_m": recorrido[-1],
        "retorno_mm": 1000*final, "punto_deteccion_m": xy[i_fallo].tolist(),
        "dosis_por_equipo_Gy": dosis_final,
        "reserva_camara_al_detectar_Gy": numerica(ros,"retorno_camara_Gy")[i_fallo],
        "dosis_camara_al_detectar_Gy": numerica(ros,"cota_camara_Gy")[i_fallo],
        "margen_minimo_reserva_Gy": margen_reserva,
        "tiempo_proceso_s": float(recursos[0]), "pico_rss_KiB": int(recursos[1]),
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("estudio", type=Path)
    args = p.parse_args()
    resultados = {caso:verificar(args.estudio/caso) for caso in ("saturacion","recuperacion")}
    texto = json.dumps(resultados,ensure_ascii=False,indent=2,default=lambda v:v.item())
    (args.estudio/"verificacion_ros_m18.json").write_text(texto+"\n",encoding="utf-8")
    print(texto)
