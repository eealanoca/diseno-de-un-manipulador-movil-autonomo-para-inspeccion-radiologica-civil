"""Coteja el mando aplicado y el paso de AETHER por obstáculos del SDF M20."""

import argparse
import csv
from hashlib import sha256
import json
from math import ceil, dist, hypot, isfinite
from pathlib import Path
from xml.etree import ElementTree as ET

from preparar import caja_sdf, radio_base


CASOS = (
    "obstaculo_simple", "bloqueo_total", "obstaculos_alternos", "obstaculo_presupuesto_bajo",
)
PASO_BARRIDO_M = 0.002
TOL = 1e-8


def leer_csv(archivo):
    with archivo.open(encoding="utf-8", newline="") as entrada:
        filas = list(csv.DictReader(entrada))
    if not filas:
        raise ValueError(f"La traza {archivo.name} no tiene muestras.")
    return filas


def numero(fila, clave):
    valor = float(fila[clave])
    if not isfinite(valor):
        raise ValueError(f"La columna {clave} contiene una muestra no finita.")
    return valor


def error_columnas(primera, segunda, campos):
    return max(abs(numero(a, x) - numero(b, y))
               for a, b in zip(primera, segunda) for x, y in campos)


def verificar_lazo(ros, gazebo, sim, periodo):
    pose_y_orden = ("t_s", "x_m", "y_m", "z_m", "yaw_rad", "v_m_s", "w_rad_s", "fase")
    errores = {
        "ros_gazebo": error_columnas(ros, gazebo, [(c, c) for c in pose_y_orden]),
        "simulink_ros": error_columnas(sim, ros, [
            ("t_s", "t_s"), ("v_aplicada_m_s", "v_m_s"), ("w_aplicada_rad_s", "w_rad_s"),
            ("v_solicitada_m_s", "v_solicitada_m20"), ("w_solicitada_rad_s", "w_solicitada_m20"),
        ]),
    }
    tiempos = [numero(fila,"t_s") for fila in ros]
    forzar = 0
    error_bloques = 0.0
    for fila in sim:
        habilitada = numero(fila,"permiso") == 1 and numero(fila,"fin") == 0
        cambio = False
        for eje, unidad in (("v", "m_s"), ("w", "rad_s")):
            entrada = numero(fila,f"{eje}_solicitada_{unidad}")
            limite = numero(fila,f"{eje}_limite_{unidad}")
            aplicada = numero(fila,f"{eje}_aplicada_{unidad}")
            esperada = max(-limite,min(entrada,limite)) if habilitada else 0.0
            error_bloques = max(error_bloques,abs(aplicada-esperada))
            cambio |= abs(aplicada-entrada)>TOL
        forzar += int(cambio)
    errores["bloques_simulink"] = error_bloques
    comprobaciones = {
        "mismo_numero_de_ciclos": len(ros) == len(gazebo) == len(sim),
        "sellos_ros_sin_huecos": all(abs(b-a-periodo)<=TOL for a,b in zip(tiempos,tiempos[1:])),
        "consignas_y_poses_conciliadas": max(errores.values()) <= TOL,
        "todos_los_ciclos_pasan_por_simulink": all(
            numero(a,"simulink_m20") == 1 and numero(a,"ciclo_simulink_m20") == i
            and numero(b,"paso") == i for i,(a,b) in enumerate(zip(ros,sim),1)),
        "protocolo_de_permiso_y_final": all(
            numero(b,"permiso") == (numero(a,"fase")<7)
            and numero(b,"fin") == (numero(a,"fase")>=8) for a,b in zip(ros,sim)),
        "un_solo_envio_terminal_con_paro": (
            sum(numero(f,"fin") for f in sim) == 1 and numero(sim[-1],"fin") == 1
            and all(abs(numero(sim[-1],c))<=TOL for c in ("v_aplicada_m_s","w_aplicada_rad_s"))),
    }
    return comprobaciones, errores, forzar


def distancia_firmada(punto, limites):
    x, y = punto
    (xmin,ymin,_), (xmax,ymax,_) = limites
    dx, dy = max(xmin-x,0.0,x-xmax), max(ymin-y,0.0,y-ymax)
    return hypot(dx,dy) if dx or dy else -min(x-xmin,xmax-x,y-ymin,ymax-y)


def paso_obstaculo(puntos, tiempos, limites, radio, galeria):
    inferior, superior = limites
    y_centro = (inferior[1]+superior[1])/2
    margenes = [distancia_firmada(p,limites)-radio for p in puntos]
    margen = min(margenes)
    cruces = []
    for i,(a,b) in enumerate(zip(puntos,puntos[1:])):
        longitud = dist(a,b)
        tramos = max(1,ceil(longitud/PASO_BARRIDO_M))
        # La distancia firmada es Lipschitz 1 a lo largo del segmento.
        separacion = longitud/tramos
        valores = [distancia_firmada((a[0]+k*(b[0]-a[0])/tramos,
                                      a[1]+k*(b[1]-a[1])/tramos),limites)-radio
                   for k in range(tramos+1)]
        margen = min(margen,min(valores)-separacion/2)
        if a[1] < y_centro <= b[1] or b[1] < y_centro <= a[1]:
            f = (y_centro-a[1])/(b[1]-a[1])
            x = a[0]+f*(b[0]-a[0])
            if not galeria[0] <= x <= galeria[1]:
                continue
            lado = "oeste" if x<inferior[0] else "este" if x>superior[0] else "sobre_caja"
            cruces.append({"t_interpolado_s": tiempos[i]+f*(tiempos[i+1]-tiempos[i]),
                           "sentido": "ida" if b[1]>a[1] else "vuelta", "lado": lado, "x_m": x})
    indice = margenes.index(min(margenes))
    return {
        "claro_minimo_muestreado_m": margenes[indice], "t_claro_minimo_s": tiempos[indice],
        "cota_inferior_barrido_interpolado_m": margen, "cruces_centro_y": cruces,
        "rebasado_en_y": any(galeria[0] <= x <= galeria[1] and y >= superior[1]+radio
                             for x, y in puntos),
    }


def verificar_geometria(carpeta, cfg, gazebo):
    sdf = carpeta/cfg["mundo"]
    huella = sha256(sdf.read_bytes()).hexdigest()
    assert huella == cfg["m20"]["sha256_sdf_ejecucion"], "El SDF registrado cambió."
    mundo = ET.parse(sdf).getroot().find("world")
    radio, ancho = radio_base(mundo)
    assert abs(radio-cfg["m20"]["radio_circunscrito_base_m"])<=TOL, "Radio del SDF distinto."
    puntos = [(numero(f,"x_m"),numero(f,"y_m")) for f in gazebo]
    tiempos = [numero(f,"t_s") for f in gazebo]
    geometrias = []
    for caja in cfg["m20"]["obstaculos"]:
        modelo = mundo.find(f"model[@name='{caja['id']}']")
        limites = caja_sdf(modelo,modelo.find("link/collision"))
        assert all(dist(sdf_ref,cfg_ref)<=TOL for sdf_ref,cfg_ref in zip(limites,(caja["min_m"],caja["max_m"]))), \
            f"Cotas de {caja['id']} no coinciden con el SDF."
        paso = paso_obstaculo(puntos,tiempos,limites,radio,caja["galeria_x_m"])
        for cruce in paso["cruces_centro_y"]:
            cruce["desvio_lateral_m"] = cruce["x_m"]-cfg["pose_inicial"][0]
        geometrias.append(dict(id=caja["id"], limites_m=limites, **paso))
    return {
        "sha256_sdf": huella, "radio_base_m": radio, "ancho_base_m": ancho,
        "obstaculos": geometrias, "recorrido_m": sum(dist(a,b) for a,b in zip(puntos,puntos[1:])),
        "alcance_y_m": max(p[1] for p in puntos), "error_regreso_m": dist(puntos[-1],cfg["pose_inicial"][:2]),
    }


def verificar_caso(carpeta):
    cfg = json.loads((carpeta/"parametros.json").read_text(encoding="utf-8"))
    ros = leer_csv(carpeta/"registro_ros_m17.csv")
    gazebo = leer_csv(carpeta/"lazo_gazebo.csv")
    sim = leer_csv(carpeta/"simulink_lazo/actuacion_simulink.csv")
    comprobaciones, errores, cambios = verificar_lazo(ros,gazebo,sim,cfg["periodo_control_s"])
    geometria = verificar_geometria(carpeta,cfg,gazebo)
    estado = (carpeta/"estado_ejecucion.txt").read_text(encoding="utf-8").strip()
    ultimo = ros[-1]
    fase_final = int(numero(ultimo,"fase"))
    tiempo_inspeccion = next((numero(f,"t_s") for f in ros if f["inspeccion_confirmada"]=="True"),None)
    tiempo_retorno = next((numero(f,"t_s") for f in ros if f["modo"]=="retorno"),None)
    inspeccion = tiempo_inspeccion is not None
    presupuestos = cfg["dosis"]["presupuesto_Gy"]
    dosis = {}
    for clave in ultimo:
        if clave.startswith("cota_") and clave.endswith("_Gy"):
            canal = clave[5:-3]
            dosis[canal] = {"maxima_Gy": max(numero(f,clave) for f in ros),
                           "final_Gy": numero(ultimo,clave),
                           "presupuesto_Gy": presupuestos.get(canal,presupuestos["general"])}
    comprobaciones.update(
        secuencia_gazebo_completa="Secuencia terminada" in estado,
        regreso_en_15_mm=fase_final==8 and geometria["error_regreso_m"]<=0.015,
        presupuesto_respetado=len(dosis)==9 and all(d["maxima_Gy"]<=d["presupuesto_Gy"]+TOL for d in dosis.values()),
        claro_positivo_del_barrido=all(o["cota_inferior_barrido_interpolado_m"]>0 for o in geometria["obstaculos"]),
    )
    rebasados = [o["rebasado_en_y"] for o in geometria["obstaculos"]]
    if carpeta.name=="obstaculo_presupuesto_bajo":
        comprobaciones["retirada_por_presupuesto"] = not inspeccion and "reserva_insuficiente" in ultimo["motivo"]
    elif cfg["m20"]["caso"] in ("obstaculo_simple","obstaculos_alternos"):
        comprobaciones["inspeccion_y_rebase"] = inspeccion and all(rebasados)
        lado_esperado = (("este", "oeste") if cfg["m20"]["caso"] == "obstaculos_alternos" else ("este",))
        comprobaciones["cruces_laterales_en_ida_y_vuelta"] = all(
            {(cruce["sentido"], cruce["lado"]) for cruce in caja["cruces_centro_y"]}
            == {("ida", lado), ("vuelta", lado)}
            for caja, lado in zip(geometria["obstaculos"], lado_esperado, strict=True))
    else:
        comprobaciones["retirada_sin_paso"] = not inspeccion and not any(rebasados) and ultimo["motivo"] in (
            "interferencia_sin_paso", "regreso_sin_paso", "bloqueo_lidar")

    recorrido_estados, selecciones = {}, {}
    ciclos_comparados = 0
    ruta_dosis_distinta = 0
    for fila in ros:
        motivo = fila["motivo"]
        if motivo and motivo not in recorrido_estados:
            recorrido_estados[motivo] = numero(fila,"t_s")
        seleccion = fila.get("ruta_elegida_m20")
        opciones = json.loads(fila.get("rutas_m20") or "[]")
        ciclos_comparados += int(len(opciones)>1)
        if seleccion == "menor_exposicion":
            peso = next((op["uso"][1] for op in opciones if op["nombre"] == seleccion), None)
            distancia = next((op["uso"][1] for op in opciones if op["nombre"] == "distancia"), None)
            ruta_dosis_distinta += int(peso is not None and (distancia is None or peso < distancia))
        if seleccion:
            selecciones[seleccion] = selecciones.get(seleccion,0)+1
    return {
        "caso": carpeta.name, "correcto": all(comprobaciones.values()), "comprobaciones": comprobaciones,
        "ciclos": {"ros":len(ros),"gazebo":len(gazebo),"simulink":len(sim)},
        "errores_maximos": errores, "ciclos_con_mando_modificado": cambios,
        "fin_s": numero(ultimo,"t_s"), "fase_final": fase_final, "motivo_final": ultimo["motivo"],
        "inspeccion_confirmada": inspeccion, "inspeccion_s": tiempo_inspeccion, "inicio_retorno_s": tiempo_retorno,
        "estado_gazebo": estado, "eventos_s": recorrido_estados,
        "ciclos_comparando_rutas": ciclos_comparados, "elecciones_de_ruta": selecciones,
        "selecciones_con_menor_prevision": ruta_dosis_distinta,
        "celdas_lidar_max": max(numero(f,"celdas_lidar_m20") for f in ros),
        "dosis_si": dosis, "geometria": geometria,
    }


def main():
    argumentos = argparse.ArgumentParser(description=__doc__)
    argumentos.add_argument("estudio",type=Path)
    argumentos.add_argument("--caso",action="append",help="Nombre de carpeta del caso a revisar.")
    argumentos.add_argument("--salida",type=Path)
    argumentos.add_argument("--sensibilidad", type=Path,
                            help="Guarda el cotejo de la corrección dosimétrica en una misma pose.")
    opciones = argumentos.parse_args()
    estados = {}
    for caso in opciones.caso or CASOS:
        if Path(caso).name != caso or caso in ("", ".", ".."):
            argumentos.error("Cada caso debe ser una carpeta hija del estudio.")
        try:
            estados[caso] = verificar_caso(opciones.estudio/caso)
        except (AssertionError, OSError, ValueError, KeyError) as error:
            estados[caso] = {"caso":caso,"correcto":False,"error":str(error)}
    texto = json.dumps(estados,indent=2,ensure_ascii=False,allow_nan=False)+"\n"
    if opciones.salida:
        opciones.salida.write_text(texto,encoding="utf-8")
    if opciones.sensibilidad:
        opciones.sensibilidad.write_text(json.dumps(sensibilidad(opciones.estudio), indent=2) + "\n",
                                           encoding="utf-8")
    print(texto,end="")
    return 0 if all(estado["correcto"] for estado in estados.values()) else 1


def sensibilidad(estudio):
    """Reevalúa el mismo hito y presupuesto con dos lecturas normalizadas."""
    from planificador import SupervisorRuta
    from dosimetro import Dosimetro

    origen = estudio / "obstaculo_simple"
    cfg = json.loads((origen / "parametros.json").read_text(encoding="utf-8"))
    raiz = Path(__file__).resolve().parents[3]
    mapa = Dosimetro(raiz/cfg["campo_openmc"], k_sigma=cfg["dosis"]["k_sigma"],
                     tasa_sin_soporte_Gy_s=cfg["dosis"]["tasa_sin_soporte_Gy_s"])
    mapa.offsets_m[0] = cfg["instrumento"]["xyz_m"]
    control = SupervisorRuta(cfg, mapa, origen/cfg["mundo"])
    pose = (10.41, 8.78, -.002, -.9)
    hito = 3
    control.acum.fill(1.55)
    salida = []
    for k in (1., 2.):
        control.correccion = k
        permiso, _, _, _, rapida = control.elegir_avance(pose, control.ruta[:hito][::-1], control.ruta[hito])
        salida.append(dict(k_gamma=k, utiliza_046=rapida, permiso=bool(permiso)))
    assert salida[0]["permiso"] and not salida[1]["permiso"]
    return dict(pose_m_rad=pose, hito=hito, dosis_previa_cada_canal_Gy=1.55, casos=salida)


if __name__ == "__main__":
    raise SystemExit(main())
