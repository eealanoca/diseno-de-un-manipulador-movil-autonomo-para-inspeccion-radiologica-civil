"""Sincroniza una misión registrada y estima alternativas locales para visualizarla."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as xml

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m16"))
from dosimetro import Dosimetro
from supervisor import Supervisor


CASOS = (
    ("nominal", "Inspección nominal", "js6300_m17/nominal", "m17",
     {"nominal_avance": 57, "nominal_inspeccion": 106}),
    ("reserva_baja", "Retirada por presupuesto de dosis", "js6300_m16/reserva_baja", "m16",
     {"reserva_baja_retirada": 67}),
    ("recuperacion", "Pérdida y recuperación de dosimetría", "js6300_m18/recuperacion", "m17",
     {"lectura_recuperada": 81}),
)
HORIZONTE_S = 2.5
INTERVALOS = 10
RADIO_HUELLA_M = 0.30
TOLERANCIA_SELLO_S = 1e-7


def leer_tabla(archivo):
    with archivo.open(newline="", encoding="utf-8-sig") as entrada:
        return list(csv.DictReader(entrada))


def numero(valor):
    if valor in (None, ""):
        return None
    n = float(valor)
    return n if np.isfinite(n) else None


def sello(control):
    return round(float(control), 8)


def pose_interpolada(t, tiempo, pose):
    return np.array([np.interp(t, tiempo, eje) for eje in pose.T])


def proyectar_movimiento(pose, v, w, tiempos):
    """Solución del movimiento rígido con velocidad y guiñada constantes."""
    x, y, z, yaw = pose
    medio_giro = w * tiempos / 2
    avance = v * tiempos * np.sinc(medio_giro / np.pi)
    return np.stack((x + avance * np.cos(yaw + medio_giro),
                     y + avance * np.sin(yaw + medio_giro),
                     np.full_like(tiempos, z), yaw + 2 * medio_giro), axis=-1)


def retornos_lidar(rangos, pose, sensor):
    offsets, orientacion, apertura, alcance = sensor
    validadas = np.isfinite(rangos) & (rangos >= alcance[0]) & (rangos < alcance[1])
    theta = np.linspace(*apertura, len(rangos))[validadas] + pose[3] + orientacion
    yaw = pose[3]
    x = pose[0] + offsets[0] * np.cos(yaw) - offsets[1] * np.sin(yaw)
    y = pose[1] + offsets[0] * np.sin(yaw) + offsets[1] * np.cos(yaw)
    return np.column_stack((x + rangos[validadas] * np.cos(theta),
                            y + rangos[validadas] * np.sin(theta)))


def leer_sensor(sdf):
    sensor = xml.parse(sdf).find(".//sensor[@name='lidar']")
    x, y, _, _, _, yaw = map(float, sensor.findtext("pose").split())
    rango = tuple(float(sensor.findtext(f"lidar/range/{limite}")) for limite in ("min", "max"))
    arco = tuple(float(sensor.findtext(f"lidar/scan/horizontal/{limite}"))
                 for limite in ("min_angle", "max_angle"))
    return (x, y), yaw, arco, rango


def metas_regreso(fila, ruta):
    if fila["modo"] == "retorno":
        meta = np.array([float(fila["meta_x_m"]), float(fila["meta_y_m"])])
        indice = np.argmin(np.linalg.norm(ruta[:, :2] - meta, axis=1))
        return ruta[:indice+1][::-1]
    return ruta[:int(fila["hito"])][::-1]


def arcos_locales(fila, pose, puntos_lidar, supervisor, acumulada):
    tiempos = np.linspace(0., HORIZONTE_S, INTERVALOS + 1)
    v, w = float(fila["v_m_s"]), float(fila["w_rad_s"])
    activo = proyectar_movimiento(pose, v, w, tiempos)
    arcos = [{"tipo": "consigna", "xy": activo[:, :2].tolist()}]
    if fila["modo"] not in {"avance", "retorno"}:
        return arcos

    velocidad = float(fila["v_max_m_s"])
    metas = metas_regreso(fila, supervisor.ruta)
    medicion_vigente = float(fila["edad_lidar_s"]) <= 0.32
    for giro in np.linspace(-.63, .63, 11):
        opcion = proyectar_movimiento(pose, velocidad, giro, tiempos)
        xy = opcion[:, :2]
        espacio = np.linalg.norm(xy[:, None] - puntos_lidar[None], axis=-1)
        colision = np.any(espacio < RADIO_HUELLA_M)
        tasa = supervisor.dosimetro.tasas(opcion)
        tasa_inicial = np.array([float(fila[f"tasa_{n}_Gy_s"]) for n in supervisor.dosimetro.nombres])
        tasa[0] = np.maximum(tasa[0], tasa_inicial)
        dosis = (np.maximum(tasa[:-1], tasa[1:]).sum(axis=0) * tiempos[1])
        reserva = supervisor.reserva(opcion[-1], metas, tasa[-1])
        uso = float(np.max((acumulada + dosis + reserva) / supervisor.limite))
        if not medicion_vigente or not np.isfinite(uso):
            tipo = "sin_permiso"
        elif colision:
            tipo = "obstaculo"
        else:
            tipo = "dosis" if uso > 1. else "posible"
        arcos.append({"tipo": tipo, "xy": xy.tolist(), "uso": numero(uso)})
    return arcos


def decision(fila):
    modo, motivo = fila["modo"], fila["motivo"]
    if modo == "fin":
        return "Base alcanzada" if int(fila["fase"]) == 8 else "Parada de protección"
    if motivo == "reserva_insuficiente":
        return "Retirada por límite de dosis"
    if motivo == "retirada_lectura_perdida":
        return ("Lectura recuperada · retirada enclavada" if fila.get("lectura_valida") == "1"
                else "Lectura caducada · retirada")
    if modo == "retorno":
        return "Regreso a la base"
    if modo == "inspeccion":
        return "Orientación e inspección del bastidor"
    if motivo:
        return "Seguimiento con supervisión de dosis"
    rapida = float(fila["v_max_m_s"]) > .40
    return "Avance rápido autorizado" if rapida else "Avance autorizado"


def cargar_supervisor(raiz, cfg, cache):
    campo = raiz / cfg["campo_openmc"]
    dosis = cfg["dosis"]
    sonda = cfg.get("instrumento", {}).get("xyz_m", cfg["montaje_dosimetro"]["xyz_m"])
    clave = campo, dosis["k_sigma"], dosis["tasa_sin_soporte_Gy_s"], tuple(sonda)
    if clave not in cache:
        huella = hashlib.sha256(campo.read_bytes()).hexdigest()
        if huella != cfg["sha256_campo_openmc"]:
            raise ValueError(f"El campo {campo.name} difiere del usado por la misión.")
        cache[clave] = Dosimetro(campo, k_sigma=clave[1], tasa_sin_soporte_Gy_s=clave[2])
        cache[clave].offsets_m[0] = sonda
    return Supervisor(cfg, cache[clave])


def preparar_caso(raiz, estudios, caso, cache):
    clave, nombre, caso_rel, registro, hitos = caso
    directorio = estudios / caso_rel
    cfg = json.loads((directorio / "parametros.json").read_text(encoding="utf-8"))
    supervisor = cargar_supervisor(raiz, cfg, cache)
    sensor = leer_sensor(directorio / cfg["mundo"])
    filas = leer_tabla(directorio / f"registro_ros_{registro}.csv")
    lazo = leer_tabla(directorio / "lazo_gazebo.csv")
    barridos = np.loadtxt(directorio / "barridos.csv", delimiter=",")
    captura = leer_tabla(directorio / "capturas/indice.csv")
    t_control = np.array([float(f["t_s"]) for f in filas])
    t_lazo = np.array([float(f["t_s"]) for f in lazo])
    if (barridos.shape != (len(filas), 92) or len(filas) != len(lazo)
            or np.any(np.diff(t_control) <= 0)
            or not np.allclose(t_control, barridos[:, 0], atol=TOLERANCIA_SELLO_S, rtol=0)
            or not np.allclose(t_control, t_lazo, atol=TOLERANCIA_SELLO_S, rtol=0)):
        raise ValueError(f"Inconsistencia de sellos de control en {directorio}")
    por_sello = {sello(t): i for i, t in enumerate(t_control)}
    poses = np.array([[float(f[c]) for c in ("x_m", "y_m", "z_m", "yaw_rad")] for f in filas])
    poses[:, 3] = np.unwrap(poses[:, 3])
    canales = supervisor.dosimetro.nombres
    foto = []
    eventos = []
    anterior = None
    for fila in filas:
        cambio = fila["modo"], fila["motivo"], fila.get("estado_lectura", "virtual")
        if cambio != anterior:
            eventos.append({"t_s": float(fila["t_s"]), "modo": cambio[0], "motivo": cambio[1],
                            "sonda": cambio[2], "prevision_046": numero(fila["utilizacion_proximo_tramo_046"])})
        anterior = cambio
    disparo = next((e for e in eventos if e["motivo"] == "reserva_insuficiente"), None)

    for cap in captura:
        i = por_sello[sello(cap["t_s"])]
        fila, movimiento = filas[i], lazo[i]
        n = int(cap["numero"])
        t = float(cap["t_s"])
        t_lidar = float(movimiento["t_lidar_s"])
        t_imagen = float(cap["t_frontal_s"])
        if (abs(t_imagen - float(movimiento["t_camara_s"])) > TOLERANCIA_SELLO_S
                or not 0 <= t - t_lidar <= .32 + TOLERANCIA_SELLO_S
                or not 0 <= t - t_imagen <= .43 + TOLERANCIA_SELLO_S):
            raise ValueError(f"Datos de percepción fuera de sincronía en {clave}, captura {n}")
        for vista in ("frontal", "planta", "perspectiva"):
            if not (directorio / f"capturas/{vista}_{n}.png").is_file():
                raise FileNotFoundError(f"Falta {vista}_{n}.png en {directorio}")
        rangos = barridos[i, 1:]
        puntos = retornos_lidar(rangos, pose_interpolada(t_lidar, t_control, poses), sensor)
        acumulada = np.array([float(fila[f"cota_{j}_Gy"]) for j in canales])
        retenida = np.array([float(fila[f"retorno_{j}_Gy"]) for j in canales])
        j = canales.index(fila["componente_margen_min"])
        arcos = arcos_locales(fila, poses[i], puntos, supervisor, acumulada)
        t_planta, t_perspectiva = float(cap["t_planta_s"]), float(cap["t_perspectiva_s"])
        pose_planta = pose_interpolada(t_planta, t_control, poses)[[0, 1, 3]]
        pose_perspectiva = pose_interpolada(t_perspectiva, t_control, poses)[:2]
        prog = numero(fila["utilizacion_proximo_tramo_046"])
        if disparo is not None and 0 <= t - disparo["t_s"] <= 7.0:
            prog = disparo["prevision_046"]
        foto.append(dict(
            numero=n, t_s=t, t_lidar_s=t_lidar, t_frontal_s=t_imagen,
            t_planta_s=t_planta, t_perspectiva_s=t_perspectiva,
            pose_planta=pose_planta.tolist(), pose_perspectiva=pose_perspectiva.tolist(),
            x_m=poses[i, 0], y_m=poses[i, 1], yaw_rad=poses[i, 3], v_m_s=float(fila["v_m_s"]),
            w_rad_s=float(fila["w_rad_s"]),
            frente_m=float(fila["frente_m"]), rangos_m=[numero(r) for r in rangos],
            modo=fila["modo"], motivo=fila["motivo"], decision=decision(fila),
            estado_lectura=fila.get("estado_lectura", "virtual"), lectura_Sv_h=numero(fila.get("indicacion_Sv_h")),
            tasa_virtual_Gy_s=numero(fila["tasa_dosimetro_Gy_s"]), componente=canales[j],
            dosis_Gy=numero(acumulada[j]), reserva_Gy=numero(retenida[j]), limite_Gy=supervisor.limite[j],
            utilizacion=numero(fila["utilizacion_prevista"]), umbral_avance=prog,
            historia=poses[:i+1:3, :2].tolist(), arcos=arcos,
        ))

    return dict(id=clave, nombre=nombre, directorio=str(directorio), cuadros=foto, hitos=hitos,
                eventos=eventos, muestras=len(filas), presupuesto_camara_Gy=cfg["dosis"]["presupuesto_Gy"]["camara"],
                cota_final_camara_Gy=numero(filas[-1]["cota_camara_Gy"]),
                error_regreso_m=float(np.linalg.norm(poses[-1, :2] - supervisor.ruta[0, :2])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida", type=Path)
    parser.add_argument("--caso", choices=[caso[0] for caso in CASOS], action="append")
    args = parser.parse_args()
    raiz = Path(__file__).resolve().parents[3]
    estudios = raiz / "control cinematica dinamica/estudios"
    cache = {}
    escenarios = [preparar_caso(raiz, estudios, caso, cache) for caso in CASOS
                  if not args.caso or caso[0] in args.caso]
    args.salida.write_text(json.dumps(dict(campo_visual=str(estudios / "js6300_m12/campo_visual.npz"),
                                           escenarios=escenarios), allow_nan=False), encoding="utf-8")
    for caso in escenarios:
        print(caso["nombre"], caso["muestras"], len(caso["cuadros"]), caso["error_regreso_m"])


if __name__ == "__main__":
    main()
