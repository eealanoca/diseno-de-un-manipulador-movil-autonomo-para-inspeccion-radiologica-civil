"""Monta el vídeo M20 con rutas de ROS 2 y capturas nativas sincronizadas de Gazebo."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np
from PIL import ImageDraw


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m19"))
from analizar import TOLERANCIA_SELLO_S, leer_tabla, numero, pose_interpolada, sello
import renderizar


CASOS = {
    "obstaculo_simple": "Desvío ante un obstáculo",
    "obstaculos_alternos": "Obstáculos alternados",
    "bloqueo_total": "Galería bloqueada",
    "obstaculo_presupuesto_bajo": "Desvío y presupuesto de dosis reducido",
}
MOTIVOS = {
    "interferencia_sin_paso": "Interferencia sin paso · retirada",
    "reserva_insuficiente": "Retirada por presupuesto de dosis",
    "regreso_sin_paso": "Parada · retorno sin paso",
    "margen_retorno_insuficiente": "Parada · margen insuficiente para regresar",
    "bloqueo_lidar": "Parada de protección por LiDAR",
    "actuacion_sin_confirmacion": "Orden inhibida · actuación sin confirmación",
    "horizonte_agotado": "Ensayo terminado por horizonte",
    "campo_sin_cobertura": "Parada · campo sin cobertura",
    "dosimetria_no_disponible": "Parada · dosimetría indisponible",
    "sin_reserva_retorno": "Parada · reserva de retorno indisponible",
    "sin_lectura_en_base": "Avance inhibido · lectura indisponible",
    "retirada_lectura_perdida": "Lectura perdida · retirada",
    "retirada_saturacion": "Lectura saturada · retirada",
}
RUTAS = {"distancia": "menor distancia", "menor_exposicion": "menor exposición"}


def leer_ruta(xy):
    linea = np.asarray(xy, dtype=float)
    if linea.ndim != 2 or linea.shape[1] != 2 or len(linea) < 2 or not np.all(np.isfinite(linea)):
        raise ValueError("La geometría de ruta de ROS 2 debe tener al menos dos puntos XY finitos.")
    return linea.tolist()


def rutas_ros(fila):
    elegida = fila.get("ruta_elegida_m20", "")
    trayectoria = json.loads(fila.get("trayectoria_m20") or "[]")
    alternativas = json.loads(fila.get("rutas_m20") or "[]")
    if bool(elegida) != bool(trayectoria):
        raise ValueError(f"Ruta elegida y geometría incoherentes en t={fila['t_s']} s.")
    arcos = []
    for alternativa in alternativas:
        if alternativa["nombre"] == elegida:
            continue
        uso = [numero(v) for v in alternativa["uso"]]
        if len(uso) != 2:
            raise ValueError("El registro de ruta debe contener las previsiones a las dos velocidades.")
        previsto = uso[1]
        tipo = "sin_permiso" if previsto is None else "dosis" if previsto > 1. else "posible"
        arcos.append(dict(tipo=tipo, xy=leer_ruta(alternativa["xy"]), nombre=alternativa["nombre"], uso=uso))
    if trayectoria:
        arcos.append(dict(tipo="consigna", xy=leer_ruta(trayectoria), nombre=elegida))
    return arcos


def decision(fila, arcos):
    modo, motivo = fila["modo"], fila.get("motivo", "")
    if modo == "fin" and int(fila["fase"]) == 8:
        if motivo == "interferencia_sin_paso":
            return "Base alcanzada tras la retirada por bloqueo"
        if motivo == "reserva_insuficiente":
            return "Base alcanzada tras la retirada por dosis"
        return "Base alcanzada"
    if modo == "fin" and motivo in {"interferencia_sin_paso", "reserva_insuficiente"}:
        return "Parada por bloqueo" if motivo == "interferencia_sin_paso" else "Parada por presupuesto de dosis"
    if motivo in MOTIVOS:
        return MOTIVOS[motivo]
    if modo == "fin":
        return "Parada de protección" if not motivo else f"Parada · {motivo.replace('_', ' ')}"
    if modo == "retorno":
        return "Retorno a la base"
    if modo == "inspeccion":
        return "Orientación e inspección del bastidor"
    if modo == "avance":
        activa = next((arco for arco in arcos if arco["tipo"] == "consigna"), None)
        if activa is not None:
            cual = RUTAS.get(activa["nombre"], activa["nombre"].replace("_", " "))
            proceso = "Desvío evaluado con LiDAR" if len(activa["xy"]) > 2 else "Avance"
            return f"{proceso} · {cual}"
    return f"Control de misión · {modo.replace('_', ' ')}"


def imagen_destacada(clave, cuadros, eventos, obstaculos):
    motivo = {"bloqueo_total": "interferencia_sin_paso",
               "obstaculo_presupuesto_bajo": "reserva_insuficiente"}.get(clave)
    if motivo:
        evento = next((e for e in eventos if e["motivo"] == motivo), None)
        if evento is not None:
            return min(cuadros, key=lambda cuadro: (cuadro["t_s"] < evento["t_s"],
                       abs(cuadro["t_s"] - evento["t_s"])))
        paradas = [c for c in cuadros if c["modo"] in {"retorno", "fin"}]
        return paradas[0] if paradas else cuadros[-1]

    avance = [c for c in cuadros if c["modo"] == "avance" and 4.5 < c["y_m"] < 8.95
              and any(a["tipo"] == "consigna" for a in c["arcos"])]
    if not avance:
        return cuadros[-1]
    # Los límites del SDF sirven exclusivamente para ubicar la captura previa al paso.
    if obstaculos:
        frente = obstaculos[-1]["min_m"][1]
        aproximacion = [c for c in avance if frente - 1.4 <= c["y_m"] <= frente - .12
                        and abs(c["x_m"] - .75) >= .05]
        if aproximacion:
            return min(aproximacion, key=lambda c: abs(c["y_m"] - (frente - .62)))
    return max(avance, key=lambda c: abs(c["x_m"] - .75))


def preparar_caso(estudio, clave):
    carpeta = (estudio / clave).resolve()
    config = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    control = leer_tabla(carpeta / "registro_ros_m17.csv")
    planta = leer_tabla(carpeta / "lazo_gazebo.csv")
    capturas = leer_tabla(carpeta / "capturas/indice.csv")
    barridos = np.loadtxt(carpeta / "barridos.csv", delimiter=",", ndmin=2)
    if not control or not capturas or "rutas_m20" not in control[0]:
        raise ValueError(f"{clave} requiere registros M20 y capturas de una ejecución de Gazebo.")
    tiempo = np.array([float(f["t_s"]) for f in control])
    t_planta = [float(f["t_s"]) for f in planta]
    if (barridos.shape != (len(control), 92) or len(planta) != len(control)
            or np.any(np.diff(tiempo) <= 0)
            or not np.allclose(tiempo, barridos[:, 0], rtol=0., atol=TOLERANCIA_SELLO_S)
            or not np.allclose(tiempo, t_planta, rtol=0., atol=TOLERANCIA_SELLO_S)):
        raise ValueError(f"Sellos de control, Gazebo o barrido LiDAR incompatibles en {clave}.")
    for campo in ("x_m", "y_m", "yaw_rad", "v_m_s", "w_rad_s", "fase"):
        if not np.allclose([float(f[campo]) for f in control], [float(f[campo]) for f in planta],
                           rtol=1.e-9, atol=1.e-9):
            raise ValueError(f"La columna {campo} de ROS 2 no coincide con Gazebo en {clave}.")
    por_sello = {sello(t): i for i, t in enumerate(tiempo)}
    poses = np.array([[float(f[eje]) for eje in ("x_m", "y_m", "yaw_rad")] for f in control])
    poses[:, 2] = np.unwrap(poses[:, 2])
    if not np.all(np.isfinite(poses)):
        raise ValueError(f"Pose no finita en {clave}.")
    presupuestos = config["dosis"]["presupuesto_Gy"]
    cuadros, eventos = [], []
    previo = None

    for fila in control:
        estado = fila["modo"], fila.get("motivo", ""), fila.get("estado_lectura", "")
        if estado != previo:
            eventos.append(dict(t_s=float(fila["t_s"]), modo=estado[0], motivo=estado[1], sonda=estado[2]))
        previo = estado

    for captura in capturas:
        n = int(captura["numero"])
        t = float(captura["t_s"])
        i = por_sello[sello(t)]
        fila, odom = control[i], planta[i]
        lidar = float(odom["t_lidar_s"])
        frontal = float(captura["t_frontal_s"])
        cenital = float(captura["t_planta_s"])
        perspectiva = float(captura["t_perspectiva_s"])
        if (abs(frontal - float(odom["t_camara_s"])) > TOLERANCIA_SELLO_S
                or any(s > t + TOLERANCIA_SELLO_S for s in (lidar, frontal, cenital, perspectiva))):
            raise ValueError(f"Captura {n} en {clave} con sellos de sensores incompatibles.")
        for vista in ("frontal", "planta", "perspectiva"):
            if not (carpeta / f"capturas/{vista}_{n}.png").is_file():
                raise FileNotFoundError(f"Falta la captura nativa {vista}_{n}.png en {clave}.")

        componente = fila.get("componente_margen_min", "")
        limite = presupuestos.get(componente, presupuestos["general"]) if componente else None
        arcos = rutas_ros(fila)
        cuadros.append(dict(
            numero=n, t_s=t, t_lidar_s=lidar, t_frontal_s=frontal,
            t_planta_s=cenital, t_perspectiva_s=perspectiva,
            pose_planta=pose_interpolada(cenital, tiempo, poses).tolist(),
            pose_perspectiva=pose_interpolada(perspectiva, tiempo, poses)[:2].tolist(),
            x_m=poses[i, 0], y_m=poses[i, 1], yaw_rad=poses[i, 2],
            v_m_s=numero(fila["v_m_s"]), v_medida_m_s=numero(fila.get("v_medida_m_s")),
            frente_m=numero(fila.get("frente_m")),
            rangos_m=[numero(r) for r in barridos[i, 1:]],
            modo=fila["modo"], motivo=fila.get("motivo", ""), decision=decision(fila, arcos),
            estado_lectura=fila.get("estado_lectura") or "sin lectura", lectura_Sv_h=numero(fila.get("indicacion_Sv_h")),
            componente=componente, dosis_Gy=numero(fila.get(f"cota_{componente}_Gy")),
            reserva_Gy=numero(fila.get(f"retorno_{componente}_Gy")), limite_Gy=limite,
            utilizacion=numero(fila.get("utilizacion_prevista")),
            umbral_avance=numero(fila.get("utilizacion_proximo_tramo_046")),
            historia=poses[:i + 1:3, :2].tolist(), arcos=arcos,
            ruta_elegida=fila.get("ruta_elegida_m20", ""), simulink=fila.get("simulink_m20") == "1",
        ))

    destacado = imagen_destacada(clave, cuadros, eventos, config.get("m20", {}).get("obstaculos", ()))
    ultimo = control[-1]
    return dict(id=clave, nombre=CASOS[clave], directorio=str(carpeta), cuadros=cuadros,
                eventos=eventos, hitos={clave: destacado["numero"]}, muestras=len(control),
                fase_final=int(ultimo["fase"]), motivo_final=ultimo.get("motivo", ""))


def leyenda_m20(lienzo):
    x, y = 1271, 733
    d = ImageDraw.Draw(lienzo)
    d.rounded_rectangle((x, y, x + 285, y + 94), 7, fill=renderizar.BLANCO, outline=renderizar.BORDE)
    colores = renderizar.COLORES
    entradas = (
        (renderizar.TINTA, "Recorrido ejecutado", False),
        (colores["posible"], "Alternativa admisible", False),
        (colores["consigna"], "Ruta elegida por ROS 2", False),
        (colores["dosis"], "Presupuesto de dosis excedido", True),
        (colores["sin_permiso"], "Alternativa sin permiso", True),
    )
    for j, (color, titulo, discontinua) in enumerate(entradas):
        yy = y + 11 + 17 * j
        linea = np.array([(x + 10, yy), (x + 36, yy)])
        if discontinua:
            renderizar.linea_discontinua(d, linea, color, 2, 5, 4)
        else:
            renderizar.trazo(d, linea, color, 3)
        d.text((x + 44, yy - 7), titulo, fill=renderizar.TINTA, font=renderizar.NOTA)


def grabar(datos, video, fotogramas):
    leyenda_original = renderizar.leyenda_trayectorias
    cuadro_original = renderizar.montar_cuadro

    def cuadro_m20(caso, cuadro, capa):
        lienzo = cuadro_original(caso, cuadro, capa)
        if cuadro["simulink"]:
            dibujo = ImageDraw.Draw(lienzo)
            dibujo.rectangle((205, 51, 590, 75), fill=renderizar.FONDO)
            dibujo.text((206, 53), "Gazebo Harmonic · ROS 2 · Simulink", fill=renderizar.SECUNDARIO,
                         font=renderizar.NOTA)
        return lienzo

    renderizar.leyenda_trayectorias = leyenda_m20
    renderizar.montar_cuadro = cuadro_m20
    try:
        renderizar.grabar(datos, video, fotogramas)
    finally:
        renderizar.leyenda_trayectorias = leyenda_original
        renderizar.montar_cuadro = cuadro_original


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("estudio", type=Path)
    parser.add_argument("video", type=Path)
    parser.add_argument("--fotogramas", type=Path)
    parser.add_argument("--datos", type=Path, help="Guarda los insumos del vídeo sincronizado en JSON.")
    parser.add_argument("--caso", choices=CASOS, action="append", help="Caso que se incluye en el vídeo.")
    args = parser.parse_args()
    if args.datos and args.datos.resolve() == args.video.resolve():
        parser.error("El vídeo y los insumos JSON requieren rutas distintas.")
    campo = Path(__file__).resolve().parents[2] / "estudios/js6300_m12/campo_visual.npz"
    casos = args.caso or CASOS
    escenarios = [preparar_caso(args.estudio, caso) for caso in dict.fromkeys(casos)]
    datos = dict(campo_visual=str(campo), escenarios=escenarios)
    grabar(datos, args.video, args.fotogramas)
    if args.datos:
        args.datos.parent.mkdir(parents=True, exist_ok=True)
        args.datos.write_text(json.dumps(datos, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    for escenario in escenarios:
        print(f"{escenario['id']}: {escenario['muestras']} decisiones; "
              f"{len(escenario['cuadros'])} capturas; cierre {escenario['fase_final']}")


if __name__ == "__main__":
    main()
