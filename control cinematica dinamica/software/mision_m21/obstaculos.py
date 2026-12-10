"""Reconstruye las detecciones M20 y estima cajas 3D a partir de retornos M21."""

from collections import deque
import csv
import importlib.util
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.ndimage import binary_dilation, label
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

M20 = Path(__file__).resolve().parents[1] / "mision_m20"
if str(M20) not in sys.path:
    sys.path.insert(0, str(M20))

from planificador import Ocupacion

especificacion = importlib.util.spec_from_file_location("aether_preparar_m20", M20 / "preparar.py")
preparar_m20 = importlib.util.module_from_spec(especificacion)
especificacion.loader.exec_module(preparar_m20)


TOL_S = 1.e-8
VECINDAD = np.ones((3, 3), dtype=bool)
HISTORIAL_S = 1.8
SEMILLAS_MIN = 3
ALTURA_M = (.035, 1.0)
SEPARACION_MAPA_M = .045
DISTANCIA_SEMILLAS_M = .19
PUNTOS_MIN = 12
DESNIVEL_MIN_M = .12
MARGEN_ASOCIACION_M = .06
ESPESOR_GRAFICO_M = .10
TOL_ORACULO_M = .06


def reconstruir_ocupacion(origen, mapa):
    """Reaplica cada barrido tal y como entró en el lazo planar M20."""
    odometria = np.genfromtxt(origen / "lazo_gazebo.csv", delimiter=",", names=True)
    barridos = np.loadtxt(origen / "barridos.csv", delimiter=",", ndmin=2)
    with (origen / "registro_ros_m17.csv").open(newline="", encoding="utf-8") as archivo:
        filas = list(csv.DictReader(archivo))
    ciclos, sellos = odometria["t_s"], odometria["t_lidar_s"]
    poses = np.column_stack([odometria[c] for c in ("x_m", "y_m", "z_m", "yaw_rad")])
    poses[:, 3] = np.unwrap(poses[:, 3])
    if barridos.shape != (len(ciclos), 92) or len(filas) != len(ciclos):
        raise ValueError("Dimensiones incompatibles en la reproducción M20.")
    np.testing.assert_allclose(barridos[:, 0], ciclos, atol=TOL_S, rtol=0)
    np.testing.assert_allclose([float(f["t_s"]) for f in filas], ciclos, atol=TOL_S, rtol=0)
    cambios = []
    anterior = 0
    for i, (ciclo, sello) in enumerate(zip(ciclos, sellos)):
        if -TOL_S <= ciclo - sello <= .32 + TOL_S:
            pose = tuple(np.interp(sello, ciclos[:i + 1], eje[:i + 1]) for eje in poses.T)
            mapa.observar(pose, barridos[i, 1:], sello)

        cuenta = int(mapa.detectado.sum())
        if cuenta != int(filas[i]["celdas_lidar_m20"]):
            raise ValueError(f"La ocupación reproducida no coincide con M20 en t={ciclo:.2f} s.")
        if cuenta != anterior:
            etiquetas, _ = label(binary_dilation(mapa.detectado, VECINDAD), VECINDAD)
            i_mapa, j_mapa = np.nonzero(mapa.detectado)
            ids = etiquetas[i_mapa, j_mapa]
            grupos = []
            for componente in np.unique(ids):
                misma = ids == componente
                if np.count_nonzero(misma) < SEMILLAS_MIN:
                    continue
                i_caja, j_caja = i_mapa[misma], j_mapa[misma]
                celdas = frozenset(zip(i_caja, j_caja))
                semillas = np.column_stack((mapa.x[j_caja], mapa.y[i_caja]))
                grupos.append((celdas, cKDTree(semillas)))
            cambios.append((float(sello), float(ciclo), grupos))
            anterior = cuenta
    return cambios, len(ciclos)


def registros_nube(carpeta, tiempos, xyz, mapa):
    config = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    datos_pose = np.loadtxt(carpeta / "poses_gazebo.csv", delimiter=",", skiprows=1)
    if len(tiempos) != len(xyz) or np.any(np.diff(tiempos) <= 0):
        raise ValueError("La reproducción requiere una nube por cada sello creciente.")
    if tiempos[0] < datos_pose[0, 0] - TOL_S or tiempos[-1] > datos_pose[-1, 0] + TOL_S:
        raise ValueError("Los sellos de las nubes quedan fuera de la reproducción de poses.")
    datos_pose[:, 6] = np.unwrap(datos_pose[:, 6])
    poses = np.column_stack([np.interp(tiempos, datos_pose[:, 0], a) for a in datos_pose[:, 1:].T])
    rotaciones = Rotation.from_euler("xyz", poses[:, 3:])
    extrinseca = np.asarray(config["extrinseca_xyz_rpy"])
    giro_sensor = Rotation.from_euler("xyz", extrinseca[3:])
    alcance_min, alcance_max = config["distancia_m"]
    for nube, pose, giro in zip(xyz, poses, rotaciones):
        plano = nube.reshape(-1, 3)
        rangos = np.linalg.norm(plano, axis=1)
        valido = np.isfinite(rangos) & (rangos >= alcance_min - 1.e-4) & (rangos < alcance_max)
        en_base = giro_sensor.apply(plano[valido]) + extrinseca[:3]
        en_mundo = giro.apply(en_base) + pose[:3]
        i, j = mapa.indice(en_mundo[:, :2]).T
        sobre_suelo = (en_mundo[:, 2] > ALTURA_M[0]) & (en_mundo[:, 2] < ALTURA_M[1])
        espacio_nuevo = mapa.distancia[i, j] > SEPARACION_MAPA_M
        yield en_mundo[sobre_suelo & espacio_nuevo]


def registrar_caja(cajas, celdas, puntos, sello, t_sensor_planar, t_control):
    if len(puntos) < PUNTOS_MIN:
        return
    inferior, superior = np.quantile(puntos, [.02, .98], axis=0)
    if superior[2] - inferior[2] < DESNIVEL_MIN_M:
        return
    caja = next((c for c in cajas if c["celdas"] & celdas), None)
    if caja is None:
        vecinas = [c for c in cajas if np.all(
            np.maximum(inferior - c["max_observado_m"], c["min_observado_m"] - superior)
            <= MARGEN_ASOCIACION_M)]
        if len(vecinas) == 1:
            caja = vecinas[0]
    if caja is None:
        caja = dict(id=f"O{len(cajas) + 1}", celdas=celdas,
                    t_detectada_s=float(sello), t_confirmada_ctrl_s=t_control,
                    t_barrido_planar_s=t_sensor_planar, min_observado_m=inferior,
                    max_observado_m=superior, respaldo=[])
        cajas.append(caja)
    caja["celdas"] |= celdas
    caja["min_observado_m"] = np.minimum(caja["min_observado_m"], inferior)
    caja["max_observado_m"] = np.maximum(caja["max_observado_m"], superior)
    caja["t_respaldo_ultimo_s"] = float(sello)
    # El oráculo posterior consulta muestras de respaldo en todos los ajustes,
    # reteniendo hasta 128 retornos uniformemente espaciados por actualización.
    paso = max(1, int(np.ceil(len(puntos) / 128)))
    caja["respaldo"].append(puntos[::paso].copy())


def exportar_caja(caja, sello):
    inferior, superior = caja["min_observado_m"], caja["max_observado_m"]
    centro = (inferior + superior) / 2
    semiejes = np.maximum(superior - inferior, ESPESOR_GRAFICO_M) / 2
    return dict(id=caja["id"], min_m=(centro - semiejes).tolist(), max_m=(centro + semiejes).tolist(),
                min_observado_m=inferior.tolist(), max_observado_m=superior.tolist(),
                t_detectada_s=caja["t_detectada_s"], t_confirmada_ctrl_s=caja["t_confirmada_ctrl_s"],
                t_barrido_planar_s=caja["t_barrido_planar_s"], celdas=len(caja["celdas"]),
                estado="observada" if sello - caja["t_respaldo_ultimo_s"] <= TOL_S else "retenida")


def cotejar_sdf(cajas, sdf):
    """Vincula cada caja estimada con la geometría reservada para validar."""
    mundo = ET.parse(sdf).getroot().find("world")
    referencias = [(m.get("name"), np.asarray(preparar_m20.caja_sdf(m, m.find("link/collision"))))
                   for m in mundo.findall("model") if m.get("name", "").startswith("m20_obstaculo_")]
    calidades = np.zeros((len(cajas), len(referencias)))
    for i, caja in enumerate(cajas):
        pts = np.vstack(caja["respaldo"])
        for j, (_, (a, b)) in enumerate(referencias):
            calidades[i, j] = np.mean(np.all((pts >= a - TOL_ORACULO_M) & (pts <= b + TOL_ORACULO_M), axis=1))

    i_cajas, i_referencias = linear_sum_assignment(-calidades)
    coincidencias = []
    for i, j in zip(i_cajas, i_referencias):
        calidad = float(calidades[i, j])
        if calidad < .9:
            continue
        caja, (nombre, (a, b)) = cajas[i], referencias[j]
        minimo, maximo = caja["min_observado_m"], caja["max_observado_m"]
        solape = np.maximum(0, np.minimum(b, maximo) - np.maximum(a, minimo))
        coincidencias.append(dict(id=caja["id"], caja_sdf=nombre,
                                  fraccion_respaldo_en_sdf=calidad,
                                  error_limites_m=np.stack((minimo - a, maximo - b)).tolist(),
                                  fraccion_extension_sdf=(solape / (b - a)).tolist()))
    return dict(cotejo_sdf=coincidencias, falsos_positivos=len(cajas) - len(coincidencias),
                sin_detectar=len(referencias) - len(coincidencias))


def detectar(origen, carpeta_nubes, tiempos, xyz):
    """Calcula envolventes causales multivista sin consultar los obstáculos del SDF."""
    config = json.loads((origen / "parametros.json").read_text(encoding="utf-8"))
    sdf = origen / config["mundo"]
    mapa = Ocupacion(sdf)
    cambios, total_ciclos = reconstruir_ocupacion(origen, mapa)
    historial = deque()
    cajas, cuadros = [], []
    grupos = []
    turno = 0
    for sello, puntos in zip(tiempos, registros_nube(carpeta_nubes, tiempos, xyz, mapa)):
        while turno < len(cambios) and cambios[turno][0] <= sello + TOL_S:
            t_sensor_planar, t_control, grupos = cambios[turno]
            turno += 1

        historial.append((sello, puntos))
        while sello - historial[0][0] > HISTORIAL_S + TOL_S:
            historial.popleft()
        if grupos:
            ventana = np.vstack([p for _, p in historial])
            for celdas, arbol in grupos:
                distancia, _ = arbol.query(ventana[:, :2], distance_upper_bound=DISTANCIA_SEMILLAS_M)
                registrar_caja(cajas, celdas, ventana[np.isfinite(distancia)], sello, t_sensor_planar, t_control)
        cuadros.append([exportar_caja(c, sello) for c in cajas])

    resumen = dict(ciclos_conciliados=total_ciclos, primera_confirmacion_celdas_s=cambios[0][1] if cambios else None,
                   nubes_con_cajas=sum(bool(c) for c in cuadros), detecciones=cuadros[-1])
    resumen.update(cotejar_sdf(cajas, sdf))
    return dict(cuadros=cuadros, resumen=resumen)
