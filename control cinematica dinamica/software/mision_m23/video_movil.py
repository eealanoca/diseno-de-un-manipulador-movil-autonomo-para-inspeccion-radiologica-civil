"""Video y láminas del cruce móvil, con mandos del selector y sensores originales."""

import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageOps
from scipy.spatial.transform import Rotation, Slerp

M21 = Path(__file__).resolve().parents[1] / "mision_m21"
sys.path.insert(0, str(M21))

from cajas_render import CAJA_COLOR, cajas_en_base, dibujar_cajas
from decision_3d import (
    CARAS_CAJA, RECORRIDO, VERTICES_CAJA, Camara, actualizar_pose, agrupar_caras,
    campo_m12, caras_elemento, dibujar_caras, robot_de_sdf, sin_pose, sombreado, suelo_radiologico, superficies, trazo,
)
from nube import SIN_RETORNO, color_rango
from obstaculos import Ocupacion
from reproduccion import (
    ALTO, ANCHO, CAJA, CONDICION, DATO, FONDO, LANCZOS, NOTA, PAPEL, SECUNDARIO,
    SECCION, TINTA, TITULO, asociar, borde, dec, escala_gamma, escala_lidar, etiqueta, fuente, serie_nativa,
)

from campo_decision import borde_movil, color_paso, dibujar_paso, validar_orden
from panel_mision import ALTO_MISION, ANCHO_MISION, PanelMision, dato, resaltar_suelo


TITULOS = {"cruce_cercano": "Cruce próximo", "cruce_anticipado": "Cruce con anticipación"}
ACCIONES = {"avance": "Avance", "espera": "Parada de protección", "desvio": "Desvío",
            "fin": "Fin de la prueba", "retorno": "Retorno", "inspeccion": "Inspección",
            "manipulacion": "Manipulación con base inmóvil"}
COLOR_RUTA = "#ec7737"
COLOR_OBSTACULO = (198., 100., 120.)


def fila_csv(path):
    with path.open(newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


def normaliza(t_s):
    return round(float(t_s), 5)


class VistaCruce:
    def __init__(self, carpeta, config, mision=False, percepcion=None):
        sdf = (carpeta / config["mundo"]).resolve()
        escena_sdf = sdf if percepcion is None else percepcion / "mundo_percepcion.sdf"
        mundo = ET.parse(escena_sdf).find("world")
        cruce = config["m23"]["cruce"]
        obstaculo = mundo.find(f"model[@name='{cruce['id']}']")
        if obstaculo is None:
            raise ValueError("El obstáculo registrado no existe en el SDF.")
        mundo.remove(obstaculo)
        self.mundo, self.origen_sdf = mundo, escena_sdf.parent
        self.distancia_muro = Ocupacion(sdf).claro if mision else None
        self.animados = self.leer_animados(percepcion) if percepcion is not None else {}
        self.cupon = "cupon_inspeccion" in self.animados
        self.brazo_nativo = any(nombre.startswith("brazo_replay_") for nombre in self.animados)
        pisos, escena = superficies(mundo, escena_sdf.parent)
        self.escena = agrupar_caras(escena)
        self.robot = agrupar_caras(robot_de_sdf(escena_sdf))
        campo = M21.parents[1] / "estudios/js6300_m12/campo_visual.npz"
        self.archivo_campo = campo
        simulacion = campo_m12(campo)
        self.suelo, self.colores = suelo_radiologico(pisos, simulacion)
        if mision:
            self.colores = resaltar_suelo(self.suelo, self.colores, simulacion)
        self.lados = np.asarray(cruce["dimensiones_m"])
        self.limites_x = tuple(config["m23"]["corredor_x_m"])
        self.radio_base = config["m20"]["radio_circunscrito_base_m"]
        filas = np.loadtxt(carpeta / "obstaculo_gazebo.csv", delimiter=",", skiprows=1, ndmin=2)
        if filas.shape[1] != 4 or len(filas) < 2 or np.any(np.diff(filas[:, 0]) <= 0):
            raise ValueError("La verdad Gazebo del obstáculo requiere t,x,y,z con sellos crecientes.")
        self.poses = filas

    def leer_animados(self, percepcion):
        columnas = ("t_s", "x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad")
        poses = {}
        for fila in fila_csv(percepcion / "poses_escena_gazebo.csv"):
            poses.setdefault(fila["modelo"], []).append([float(fila[c]) for c in columnas])
        animados = {}
        for nombre, registros in poses.items():
            tabla = np.asarray(registros)
            if len(tabla) < 2 or np.any(np.diff(tabla[:, 0]) <= 0.):
                raise ValueError(f"El modelo {nombre} requiere poses con sellos crecientes.")
            modelo = self.mundo.find(f"model[@name='{nombre}']")
            self.mundo.remove(modelo)
            malla = []
            for visual in modelo.findall("link/visual"):
                pose = sin_pose(visual)
                color = 255. * np.fromstring(visual.findtext("material/diffuse", ".45 .52 .57 1"), sep=" ")[:3]
                for cara in caras_elemento(visual, self.origen_sdf, limite=140):
                    local = actualizar_pose(cara, pose)
                    malla.append((local, sombreado(local, color), nombre == "cupon_inspeccion"))
            tiempo = tabla[:, 0]
            animados[nombre] = (agrupar_caras(malla), tiempo, tabla[:, 1:4],
                                 Slerp(tiempo, Rotation.from_euler("xyz", tabla[:, 4:])))
        return animados

    def render(self, fila, historia, trayectoria, cajas, decision, ancho, alto, *,
               geometria_articulada=None, enfoque=None, progreso_zoom=0., ampliacion=1., t_escena_s=None):
        imagen = Image.new("RGB", (2 * ancho, 2 * alto), "#e0e9ef")
        dibujo = ImageDraw.Draw(imagen)
        pose = np.array([float(fila[k]) for k in ("x_m", "y_m", "z_m")])
        yaw = float(fila["yaw_rad"])
        camara = Camara(np.array([pose[0], pose[1], 0.]), yaw, 2 * ancho, 2 * alto)
        if enfoque is not None:
            punto, _ = camara.proyectar(enfoque)
            destino = camara.dimensiones * (.50, .46)
            camara.centro += (1. - ampliacion) * (punto - camara.centro) + progreso_zoom * (destino - punto)
            camara.focal *= ampliacion
        uv, prof = camara.proyectar(self.suelo)
        visibles = ((prof > .12).all(axis=1) & (uv.min(axis=1) <= [2 * ancho, 2 * alto]).all(axis=1)
                    & (uv.max(axis=1) >= 0.).all(axis=1))
        for cara, color in zip(uv[visibles], self.colores[visibles]):
            dibujo.polygon([tuple(p) for p in cara], fill=tuple(color))
        paso = Image.new("RGBA", imagen.size, (0, 0, 0, 0))
        dibujo_paso = ImageDraw.Draw(paso)
        candidatas = decision.get("candidatos", ())
        horizonte = float(decision.get("horizonte_retorno_s", 0.))
        if horizonte:
            for sentido in (1., -1.):
                dibujar_paso(dibujo_paso, camara, candidatas, pose, yaw, self.limites_x, self.distancia_muro,
                             sentido=sentido, radio=self.radio_base, horizonte=horizonte)
        else:
            dibujar_paso(dibujo_paso, camara, candidatas, pose, yaw, self.limites_x, self.distancia_muro)
        paso = paso.filter(ImageFilter.GaussianBlur(3.1 if horizonte else 1.8))
        imagen.paste(paso, (0, 0), paso)
        trazo(dibujo, camara, historia, .050, RECORRIDO, 7)
        if trayectoria is not None:
            if horizonte:
                elegida = next(c for c in candidatas if c["seleccionada"])
                trayectoria = borde_movil(elegida, yaw, self.radio_base, horizonte)
            trazo(dibujo, camara, trayectoria, .065, "#fff4eb", 9)
            trazo(dibujo, camara, trayectoria, .065, COLOR_RUTA, 5)
        if decision.get("modo") == "espera" or decision.get("regimen_retorno") == "espera":
            angulos = np.linspace(0., 2 * np.pi, 49)
            radio = .42 if horizonte else .34
            anillo = pose[:2] + radio * np.column_stack((np.cos(angulos), np.sin(angulos)))
            trazo(dibujo, camara, anillo, .076, "#f8eee1", 16)
            trazo(dibujo, camara, anillo, .076, COLOR_RUTA, 9)
        elif horizonte and decision.get("seleccion") and abs(decision["seleccion"][0]) < 1.e-8:
            w = decision["seleccion"][1]
            angulos = yaw + np.linspace(0., w * horizonte, 21)
            radio = self.radio_base + .14
            arco = pose[:2] + radio * np.column_stack((np.cos(angulos), np.sin(angulos)))
            rumbo = np.array([np.cos(angulos[-1]), np.sin(angulos[-1])])
            marca = pose[:2] + np.array([[radio - .05], [radio + .05]]) * rumbo
            for tramos in (arco, marca):
                trazo(dibujo, camara, tramos, .076, "#fff4eb", 12)
                trazo(dibujo, camara, tramos, .076, COLOR_RUTA, 6)
        centro = np.array([np.interp(float(fila["t_s"]), self.poses[:, 0], eje) for eje in self.poses[:, 1:].T])
        obstaculo = ((VERTICES_CAJA * self.lados) + centro)[CARAS_CAJA]
        caras = agrupar_caras([(f, sombreado(f, np.asarray(COLOR_OBSTACULO)), True) for f in obstaculo])
        moviles = geometria_articulada
        if moviles is None:
            pose_robot = np.array([*pose, 0., 0., yaw])
            moviles = [(actualizar_pose(caras, pose_robot), colores, bordes) for caras, colores, bordes in self.robot]
        if self.animados:
            sello = float(fila["t_s"]) if t_escena_s is None else t_escena_s
            moviles = list(moviles)
            for malla, tiempo, xyz, giro in self.animados.values():
                desplazamiento = [np.interp(sello, tiempo, eje) for eje in xyz.T]
                matriz = giro(np.clip(sello, tiempo[0], tiempo[-1])).as_matrix()
                moviles.extend((c @ matriz.T + desplazamiento, rgb, b) for c, rgb, b in malla)
        dibujar_caras(dibujo, camara, [*self.escena, *moviles, *caras])
        if cajas:
            dibujar_cajas(dibujo, camara.proyectar, cajas, escala=2.)
        return imagen.resize((ancho, alto), LANCZOS)


def fila_decisiones(carpeta):
    with (carpeta / "decision_m23.jsonl").open(encoding="utf-8") as archivo:
        decisiones = [json.loads(linea) for linea in archivo if linea.strip()]
    sellos = [normaliza(d["t_s"]) for d in decisiones]
    if not sellos or any(a >= b for a, b in zip(sellos, sellos[1:])):
        raise ValueError("Se requieren decisiones ROS 2 con sellos crecientes y únicos.")
    for decision in decisiones:
        validar_orden(decision)
    return dict(zip(sellos, decisiones))


def movimiento(d):
    elegida = next((c for c in d.get("candidatos", ()) if c["seleccionada"]), None)
    ruta = elegida.get("xy") if elegida else None
    if ruta is None:
        return None
    puntos = np.asarray(ruta, dtype=float)
    if puntos.ndim != 2 or puntos.shape[1] != 2 or not np.isfinite(puntos).all():
        raise ValueError(f"Trayectoria inválida en t={d['t_s']}.")
    minimo = .001 if d.get("regimen_retorno") else .02
    return puntos if len(puntos) > 1 and np.max(np.linalg.norm(puntos - puntos[0], axis=1)) > minimo else None


def cajas_al_sello(decisiones, sello_nube):
    """Mantiene la estimación causal anterior al sello de imagen 3D."""
    validas = [d for d in decisiones.values() if d.get("t_lidar_s") is not None
               and 0. <= float(d["t_lidar_s"]) <= sello_nube + 1.e-7]
    if not validas or not validas[-1].get("caja") or sello_nube - float(validas[-1]["t_lidar_s"]) > .6:
        return []
    fila = validas[-1]
    caja = fila["caja"]
    velocidad = np.asarray(caja.get("velocidad_m_s", (0., 0.)), dtype=float)
    desfase = (sello_nube - float(fila["t_s"])) * velocidad
    base = np.array([desfase[0], desfase[1], 0.])
    minimo = (np.asarray(caja["min_m"]) + base).tolist()
    maximo = (np.asarray(caja["max_m"]) + base).tolist()
    return [dict(caja, min_m=minimo, max_m=maximo)]


def ajustar_altura(cajas, xyz, pose, superficie):
    """Acota la altura con la nube del mismo sello dentro de la huella planar."""
    if not cajas:
        return []
    puntos = xyz.reshape(-1, 3)
    puntos = puntos[np.isfinite(puntos).all(axis=1)]
    base = puntos @ superficie.giro_sensor.T + superficie.montaje[:3]
    mundo = Rotation.from_euler("xyz", pose[3:]).apply(base) + pose[:3]
    ajustadas = []
    for caja in cajas:
        minimo, maximo = np.asarray(caja["min_m"], dtype=float), np.asarray(caja["max_m"], dtype=float)
        subregion = ((mundo[:, :2] >= minimo[:2] - .035).all(axis=1)
                     & (mundo[:, :2] <= maximo[:2] + .035).all(axis=1)
                     & (mundo[:, 2] >= .035) & (mundo[:, 2] <= maximo[2] + .14))
        z = mundo[subregion, 2]
        medida = len(z) >= 9 and np.ptp(z) > .10
        if medida:
            minimo[2], maximo[2] = np.quantile(z, [.02, .98])
        ajustadas.append(dict(caja, min_m=minimo.tolist(), max_m=maximo.tolist(), altura_3d=bool(medida)))
    return ajustadas


def montar(carpeta, titulo, radio, fila, historia, decision, captura, cajas,
           proyector, superficie, xyz, pose_lidar, t_nube, vista, panel=None):
    imagen = Image.new("RGB", (ANCHO, ALTO), FONDO)
    d = ImageDraw.Draw(imagen)
    t_ctrl, t_rgb = float(fila["t_s"]), float(captura["t_frontal_s"])
    etiqueta(d, (24, 17), "AETHER  /  Obstáculo móvil en el JS6300", TITULO)
    etiqueta(d, (26, 58), titulo + "  ·  Carga de 2 kg", CONDICION, SECUNDARIO)
    etiqueta(d, (1702, 27), f"Tiempo de misión   {dec(t_ctrl, 1)} s", DATO, TINTA, "ra")
    sistema = "Gazebo Harmonic  ·  ROS 2"
    if fila.get("simulink_m20") == "1":
        sistema += "  ·  Simulink"
    etiqueta(d, (1702, 63), sistema, CONDICION, SECUNDARIO, "ra")

    borde(d, (24, 97, 1100, 855))
    etiqueta(d, (40, 109), "Decisiones proyectadas en el piso", SECCION)
    escala_gamma(d)
    ruta = movimiento(decision)
    cajas_control = [decision["caja"]] if decision.get("caja") else []
    if panel is None:
        imagen.paste(vista.render(fila, historia, ruta, cajas_control, decision, 1050, 657), (37, 142))
    elif (ruta is None and not decision.get("regimen_retorno") and fila.get("trayectoria_m20")
          and fila.get("modo") in ("avance", "retorno")):
        plan = np.asarray(json.loads(fila["trayectoria_m20"]), dtype=float)
        if len(plan) > 1:
            distancias = np.r_[0., np.cumsum(np.linalg.norm(np.diff(plan, axis=0), axis=1))]
            horizonte_local = min(float(distancias[-1]), 1.25)
            pasos = np.r_[distancias[distancias < horizonte_local], horizonte_local]
            ruta = np.column_stack([np.interp(pasos, distancias, q) for q in plan.T])
    if decision.get("modo") == "espera":
        estado = "Parada de contingencia" if decision.get("paro_contingencia") else "Parada ante el cruce"
        d.rounded_rectangle((51, 155, 324, 191), 4, fill="#152c3d")
        etiqueta(d, (61, 160), estado, CONDICION, PAPEL)
    barra_paso(d, 45, 810, 195)
    d.line((465, 825, 490, 825), fill=RECORRIDO, width=4)
    etiqueta(d, (500, 825), "Recorrido", NOTA, SECUNDARIO, "lm")
    d.line((581, 825, 611, 825), fill=COLOR_RUTA, width=4)
    etiqueta(d, (619, 825), "Maniobra elegida", NOTA, SECUNDARIO, "lm")
    d.line((781, 825, 811, 825), fill=CAJA_COLOR, width=4)
    etiqueta(d, (819, 825), "Seguimiento LiDAR", NOTA, SECUNDARIO, "lm")

    borde(d, (1115, 97, 1704, 460))
    etiqueta(d, (1130, 108), "Cámara frontal", SECCION)
    etiqueta(d, (1688, 116), f"{dec(t_rgb, 2)} s", NOTA, SECUNDARIO, "ra")
    archivo = captura.get("ruta_rgb") or carpeta / "capturas" / f"frontal_{int(captura['numero'])}.png"
    with Image.open(archivo) as foto:
        rgb = ImageOps.contain(foto.convert("RGB"), (562, 306), LANCZOS)
    d.rectangle((1128, 142, 1690, 448), fill="#102334")
    imagen.paste(rgb, (1128 + (562 - rgb.width) // 2, 142 + (306 - rgb.height) // 2))

    borde(d, (1115, 471, 1704, 855))
    etiqueta(d, (1130, 482), "LiDAR 3D · superficie y rango", SECCION)
    etiqueta(d, (1688, 490), f"{dec(t_nube, 2)} s", NOTA, SECUNDARIO, "ra")
    rango, total = proyector.proyectar(xyz)
    x, y, _, _, _, yaw = pose_lidar
    c, s = np.cos(yaw), np.sin(yaw)
    rot = np.array([[c, -s], [s, c]])
    ruta_local = (ruta - [x, y]) @ rot if ruta is not None else None
    cajas = ajustar_altura(cajas, xyz, pose_lidar, superficie)
    lidar, caras = superficie.render(xyz, ruta_local, radio, cajas=cajas_en_base(cajas, pose_lidar), fuente=CAJA)
    imagen.paste(lidar, (1128, 517))
    if cajas:
        nombre = "Caja LiDAR · altura 3D" if all(c["altura_3d"] for c in cajas) else "Caja LiDAR · altura nominal"
        d.rounded_rectangle((1135, 525, 1361, 554), 5, fill="#172433", outline="#75889d")
        etiqueta(d, (1142, 531), nombre, NOTA, "#fff0f8")
    recuadro = Image.fromarray(color_rango(rango), mode="RGB").resize((159, 80), LANCZOS)
    d.rectangle((1518, 523, 1684, 633), fill="#172433", outline="#728292")
    etiqueta(d, (1524, 526), "Profundidad frontal", NOTA, "#f3f5f5")
    imagen.paste(recuadro, (1522, 549))
    escala_lidar(d, 1130, 806)
    d.rectangle((1451, 810, 1464, 823), fill=SIN_RETORNO, outline="#ccd8de")
    etiqueta(d, (1473, 806), "Sin retorno", NOTA, SECUNDARIO)
    eta = int(np.isfinite(rango).sum())
    etiqueta(d, (1688, 806), f"{dec(100 * eta / rango.size, 1)} % válido", NOTA, SECUNDARIO, "ra")

    borde(d, (24, 868, 1704, 981))
    modo = decision.get("modo", fila.get("modo", ""))
    accion = ACCIONES.get(modo, modo.replace("_", " ").capitalize())
    v, w = (float(fila[campo]) for campo in ("v_m_s", "w_rad_s"))
    seguimiento = decision.get("caja")
    gamma = fila.get("indicacion_Sv_h", "")
    gamma = float(gamma) if gamma and np.isfinite(float(gamma)) else None
    datos = (
        (42, "Decisión registrada", accion),
        (490, "Obstáculo LiDAR", "En seguimiento" if seguimiento else "Sin seguimiento"),
        (885, "Sonda gamma [Sv/h]", dec(gamma, 3)),
        (1250, "Orden v [m/s]  /  ω [rad/s]", f"{dec(v, 2)}  /  {dec(w, 2)}"),
    )
    for x, nombre, valor in datos:
        etiqueta(d, (x, 882), nombre, CONDICION, SECUNDARIO)
        etiqueta(d, (x, 912), valor, DATO)
    if seguimiento and seguimiento.get("velocidad_m_s") is not None:
        vx, vy = seguimiento["velocidad_m_s"]
        pie = f"Velocidad estimada del obstáculo (x, y)   {dec(float(vx), 2)} / {dec(float(vy), 2)} m/s"
        etiqueta(d, (42, 952), pie, NOTA, SECUNDARIO)
    if panel is not None:
        if fila.get("motivo", "").startswith("reserva_insuficiente") and modo == "retorno":
            accion = "Retirada por presupuesto de dosis"
        elif modo == "retorno" and fila.get("inspeccion") == "1":
            accion = "Retorno tras la inspección"
        elif int(fila.get("fase", 0)) == 8:
            accion = "Regreso a la base"
        imagen = panel.componer(imagen, titulo, fila, decision, historia, vista, ruta, cajas_control, accion)
    return imagen, total, eta, caras


def ajuste_por_caja(decision):
    referencia = decision.get("referencia_retorno")
    return (referencia is not None and decision.get("caja") is not None
            and not np.allclose(referencia, decision["aplicada"], atol=1.e-7, rtol=0.))


def sellos_capturas(capturas, decisiones, mostrar_ajuste):
    """Asocia los ajustes breves a una imagen anterior con vigencia de control."""
    sellos = [normaliza(c["t_s"]) for c in capturas]
    if mostrar_ajuste:
        rgb = [float(c["t_frontal_s"]) for c in capturas]
        for sello, decision in decisiones.items():
            if not ajuste_por_caja(decision) or sello in sellos:
                continue
            indice = int(np.searchsorted(rgb, sello, side="right")) - 1
            if indice >= 0 and 0. <= sello - rgb[indice] <= .43:
                anterior = sellos[indice - 1] if indice else -np.inf
                siguiente = sellos[indice + 1] if indice + 1 < len(sellos) else np.inf
                if anterior < sello < siguiente:
                    sellos[indice] = sello
    return sellos


def preparar_cuadros(carpeta, nubes, mostrar_ajuste=False):
    t_nubes, xyz, control, proyector, superficie, poses = serie_nativa(nubes, carpeta)
    decisiones = fila_decisiones(carpeta)
    capturas = fila_csv(carpeta / "capturas/indice.csv")
    sellos_control = sellos_capturas(capturas, decisiones, mostrar_ajuste)
    indice_rgb = nubes / "rgb/indice.csv"
    if indice_rgb.is_file():
        native = fila_csv(indice_rgb)
        t_rgb_nativo = np.array([float(f["t_s"]) for f in native])
        if len(native) < 2 or np.any(np.diff(t_rgb_nativo) <= 0.):
            raise ValueError("La cámara ROS 2 requiere capturas con sellos crecientes.")
        for captura, t_control in zip(capturas, sellos_control, strict=True):
            solicitado = min(float(captura["t_frontal_s"]), t_control)
            k = max(0, int(np.searchsorted(t_rgb_nativo, solicitado + 1.e-8, side="right")) - 1)
            if t_rgb_nativo[k] > t_control + 1.e-7 or solicitado - t_rgb_nativo[k] > 1.001:
                raise ValueError(f"No hay imagen nativa vigente para el ciclo {t_control:g} s.")
            captura["ruta_rgb"] = indice_rgb.parent / native[k]["archivo"]
            captura["t_frontal_s"] = native[k]["t_s"]
    cuadros = []
    for captura, t_s in zip(capturas, sellos_control, strict=True):
        if t_s not in control or t_s not in decisiones:
            raise ValueError(f"Captura sin ciclo ROS 2 asociado en {carpeta.name}, t={t_s}.")
        fila, decision = control[t_s], decisiones[t_s]
        v, w = (float(fila[campo]) for campo in ("v_m_s", "w_rad_s"))
        aplicada = decision.get("aplicada")
        if aplicada is not None and not np.allclose(aplicada, (v, w), atol=1.e-7):
            raise ValueError(f"Orden ROS 2 y acuse distintos en {carpeta.name}, t={t_s}.")
        t_rgb = float(captura["t_frontal_s"])
        indice, diferencia = asociar(t_nubes, t_rgb)
        if t_nubes[indice] > t_s + 1.e-7:
            raise ValueError(f"Nube posterior al ciclo de control en {carpeta.name}, t={t_s}.")
        historia = [[float(f[c]) for c in ("x_m", "y_m")]
                    for sello, f in control.items() if sello <= t_s]
        cajas = cajas_al_sello({t: d for t, d in decisiones.items() if t <= t_s}, t_nubes[indice])
        cuadros.append((fila, np.asarray(historia), decision, captura, cajas, indice, diferencia))
    if not cuadros:
        raise ValueError(f"No hay capturas originales en {carpeta}.")
    return cuadros, t_nubes, xyz, proyector, superficie, poses


def preferencia(cuadro, modo_preferido):
    etapa = cuadro[2]
    modo = etapa.get("modo", "")
    caja = etapa.get("caja")
    if not caja:
        return 4, 0.
    if modo == modo_preferido:
        centro = caja.get("centro_m", (.75,))
        dist = abs(float(centro[0]) - .75)
        if modo == "desvio":
            peso = sum(float(c["peso"]) for c in etapa.get("candidatos", ()) if c["v_m_s"] > 0.)
            dist += 1.2 * (1. - peso)
        return 1 if etapa.get("paro_contingencia") else 0, dist
    return (2 if modo in ("espera", "desvio") else 3), 0.


def barra_paso(dibujo, x, y, ancho):
    etiqueta(dibujo, (x, y), "Preferencia de paso [%]", NOTA, SECUNDARIO)
    x_delta = x + 198
    for i in range(ancho):
        rgb = tuple(int(c) for c in color_paso(i / (ancho - 1)))
        dibujo.line((x_delta + i, y + 3, x_delta + i, y + 13), fill=rgb)
    for valor in (0, 25, 50, 100):
        px = x_delta + round((ancho - 1) * valor / 100)
        etiqueta(dibujo, (px, y + 16), str(valor), NOTA, SECUNDARIO, "mt")


def comparar(filas):
    """Contrasta dos instantes de control con el campo situado en la calzada."""
    imagen = Image.new("RGB", (1220, 543), PAPEL)
    d = ImageDraw.Draw(imagen)
    for i, (cuadro, titulo) in enumerate(list(filas.values())[:2]):
        x = 8 + 610 * i
        etiqueta(d, (x + 2, 10), titulo, SECCION)
        escena = cuadro.crop((260, 250, 851, 620)).resize((590, 369), LANCZOS)
        imagen.paste(escena, (x, 45))
        if titulo.find("Parada") >= 0:
            d.rounded_rectangle((x + 11, 58, x + 105, 88), 4, fill="#152c3d")
            etiqueta(d, (x + 18, 61), "Detención", NOTA, PAPEL)
    barra_paso(d, 18, 439, 255)
    d.line((520, 452, 553, 452), fill=COLOR_RUTA, width=4)
    etiqueta(d, (562, 452), "Maniobra elegida", CONDICION, SECUNDARIO, "lm")
    d.line((750, 452, 783, 452), fill=CAJA_COLOR, width=4)
    etiqueta(d, (794, 452), "Seguimiento LiDAR", CONDICION, SECUNDARIO, "lm")
    etiqueta(d, (18, 498), "El campo agrega los pesos del selector sobre el piso por delante de AETHER.", CONDICION, SECUNDARIO)
    return imagen


def datos_retorno(decision):
    candidatas = decision.get("candidatos", ()) if decision.get("regimen_retorno") else ()
    if not candidatas:
        return dict.fromkeys(("regimen_retorno", "candidatas_retorno", "viables_retorno", "peso_elegida"), "")
    peso = next((c["peso"] for c in candidatas if c["seleccionada"]), "")
    return dict(regimen_retorno=decision["regimen_retorno"], candidatas_retorno=len(candidatas),
                viables_retorno=sum(c["admisible"] for c in candidatas), peso_elegida=peso)


def hitos_retorno(cuadros):
    seguimiento, giros, acoples, ajustes = [], [], [], []
    for i, (fila, _, d, *_resto) in enumerate(cuadros):
        regimen = d.get("regimen_retorno")
        if not regimen or not d.get("seleccion"):
            continue
        v, w = d["seleccion"]
        if ajuste_por_caja(d):
            ajustes.append((i, -d["t_s"]))
        if regimen == "seguimiento" and v > 0.:
            laterales = [c["w_rad_s"] for c in d["candidatos"] if c["peso"] >= .015 and c["v_m_s"] > 0.]
            amplitud = np.ptp(laterales) if len(laterales) > 1 else 0.
            seguimiento.append((i, (v >= .10, dato(fila, "indicacion_Sv_h") or 0., amplitud, v)))
        elif abs(v) < 1.e-8 and abs(w) >= 1.e-8:
            giros.append((i, (regimen == "orientacion", abs(w))))
        elif regimen == "acople" and v < 0.:
            acoples.append((i, (-v, -abs(w))))
    rotulos = ((seguimiento, "retorno_m25"), (giros, "giro_m25"), (acoples, "acople_m25"),
               (ajustes, "ajuste_m25"))
    return [(max(lista, key=lambda hito: hito[1])[0], nombre) for lista, nombre in rotulos if lista]


def emitir(args, entrada=None):
    fotogramas = {}
    imagenes_mision = []
    columnas = ("caso", "captura", "t_control_s", "t_rgb_s", "t_nube_s", "desfase_rgb_nube_s",
                "decision", "cajas", "retornos_validos", "pixeles_validos", "caras_nube")
    registro = "sincronizacion_figuras.csv" if args.solo_figuras and args.mision_completa else "sincronizacion_video.csv"
    campos_dosis = ("indicacion_Sv_h", "indicacion_acumulada_parcial_Sv", "cota_camara_Gy",
                   "retorno_camara_Gy", "utilizacion_prevista", "estado_lectura")
    if args.mision_completa:
        columnas += campos_dosis
    if args.retorno_m25:
        columnas += tuple(datos_retorno({}))
    with (args.destino / registro).open("w", newline="", encoding="utf-8") as salida:
        tabla = csv.writer(salida)
        tabla.writerow(columnas)
        for caso in args.caso:
            carpeta = args.estudio / caso
            con_nubes = carpeta / args.nubes
            config = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
            titulo = TITULOS.get(caso, caso.replace("_", " ").capitalize())
            radio = config["m20"]["radio_circunscrito_base_m"]
            cuadros, tiempos, xyz, proyector, superficie, poses = preparar_cuadros(
                carpeta, con_nubes, mostrar_ajuste=args.retorno_m25)
            percepcion = con_nubes if (con_nubes / "poses_escena_gazebo.csv").is_file() else None
            vista = VistaCruce(carpeta, config, args.mision_completa, percepcion)
            panel = PanelMision(config, vista.archivo_campo, fila_csv(carpeta / "registro_ros_m17.csv"),
                                vista.mundo, vista.origen_sdf) \
                if args.mision_completa else None
            hito_inspeccion = None
            hito_lectura = None
            hito_retiro = None
            if panel is not None:
                inspecciones = [i for i, (f, *_otro) in enumerate(cuadros) if f.get("modo") == "inspeccion"]
                hito_inspeccion = max(inspecciones, key=lambda i: dato(cuadros[i][0], "pixeles") or 0.,
                                      default=None)
                hito_lectura = max(range(len(cuadros)), key=lambda i: dato(cuadros[i][0], "indicacion_Sv_h") or 0.)
                hito_retiro = next((i for i, (f, *_otro) in enumerate(cuadros)
                                   if f.get("modo") == "retorno" and f.get("motivo") == "reserva_insuficiente"), None)
                if args.hasta_inspeccion and inspecciones:
                    cuadros = cuadros[:inspecciones[-1] + 1]
                    if hito_lectura >= len(cuadros):
                        hito_lectura = max(range(len(cuadros)),
                                           key=lambda i: dato(cuadros[i][0], "indicacion_Sv_h") or 0.)
            modo_preferido = "desvio" if caso.startswith("cruce_anticipado") else "espera"
            hito = min(range(len(cuadros)), key=lambda i: preferencia(cuadros[i], modo_preferido))
            version = "m25" if args.retorno_m25 else "m24"
            destacados = [(hito_inspeccion, f"bastidor_{version}"), (hito_lectura, f"lectura_maxima_{version}"),
                           (hito_retiro, f"retirada_{version}")]
            if args.retorno_m25:
                destacados += hitos_retorno(cuadros)
                if not any(n == "retorno_m25" for _, n in destacados):
                    raise ValueError(f"El registro de {caso} no contiene capturas de selección en marcha de regreso.")
            hitos = {hito, *(i for i, _ in destacados)}
            for i, (fila, historia, decision, captura, cajas, indice, desfase) in enumerate(cuadros):
                if entrada is None and i not in hitos:
                    continue
                imagen, retornos, pixeles, caras = montar(
                    carpeta, titulo, radio, fila, historia, decision, captura, cajas,
                    proyector, superficie, xyz[indice], poses[indice], tiempos[indice], vista, panel,
                )
                if entrada is not None:
                    entrada.write(imagen.tobytes())
                if i == hito:
                    nombre = ACCIONES.get(decision.get("modo"), decision.get("modo", ""))
                    pie = f"{titulo}  ·  {nombre}  ·  {dec(float(fila['t_s']), 1)} s"
                    fotogramas[caso] = imagen, pie
                    imagen.save(args.destino / f"{caso}.png", optimize=True)
                datos = datos_retorno(decision) if args.retorno_m25 else {}
                for objetivo, nombre in destacados:
                    if i == objetivo and panel is not None:
                        sufijo = "" if len(args.caso) == 1 or caso == "cruce_anticipado" else "_" + caso
                        archivo_png = f"{nombre}{sufijo}.png"
                        imagen.save(args.destino / archivo_png, optimize=True)
                        meta = dict(archivo=archivo_png, caso=caso, t_s=float(fila["t_s"]),
                                    t_rgb_s=float(captura["t_frontal_s"]), t_nube_s=float(tiempos[indice]),
                                    campos={k: fila.get(k, "") for k in campos_dosis})
                        if datos.get("regimen_retorno"):
                            meta["retorno"] = {**datos, "aplicada": decision["aplicada"]}
                        imagenes_mision.append(meta)
                registro_fila = (caso, captura["numero"], fila["t_s"], captura["t_frontal_s"],
                                 tiempos[indice], round(desfase, 7), decision.get("modo"),
                                 len(cajas), retornos, pixeles, caras)
                if args.mision_completa:
                    registro_fila += tuple(fila.get(k, "") for k in campos_dosis)
                registro_fila += tuple(datos.values())
                tabla.writerow(registro_fila)
            print(caso, f"{len(cuadros)} capturas emparejadas", flush=True)
    if imagenes_mision:
        version = "m25" if args.retorno_m25 else "m24"
        (args.destino / f"capturas_destacadas_{version}.json").write_text(
            json.dumps(imagenes_mision, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    if len(fotogramas) >= 2 and not args.mision_completa:
        comparar(fotogramas).save(args.destino / "comparacion_cruce_m23.png", optimize=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("estudio", type=Path)
    parser.add_argument("--destino", type=Path)
    parser.add_argument("--nubes", default="nube_3d", help="Subdirectorio M21-compatible dentro de cada caso.")
    parser.add_argument("--caso", action="append")
    parser.add_argument("--solo-figuras", action="store_true")
    parser.add_argument("--mision-completa", action="store_true", help="Activa la planta OpenMC y dosimetría M24.")
    parser.add_argument("--retorno-m25", action="store_true", help="Misión completa con decisiones de regreso M25.")
    parser.add_argument("--hasta-inspeccion", action="store_true", help="Concluye el video al acabar la inspección.")
    args = parser.parse_args()
    if args.retorno_m25 and args.hasta_inspeccion:
        parser.error("--retorno-m25 requiere capturas posteriores a la inspección.")
    args.mision_completa |= args.retorno_m25
    if args.hasta_inspeccion and not args.mision_completa:
        parser.error("--hasta-inspeccion requiere --mision-completa.")
    args.caso = args.caso or (["cruce_cercano"] if args.mision_completa else list(TITULOS))
    args.destino = args.destino or args.estudio
    args.destino.mkdir(parents=True, exist_ok=True)
    if args.solo_figuras:
        emitir(args)
        return
    version = "m25" if args.retorno_m25 else "m24"
    nombre = f"aether_js6300_mision_{version}" if args.mision_completa else "aether_js6300_cruce_m23"
    provisional = args.destino / f"{nombre}.temporal.mp4"
    destino = args.destino / f"{nombre}.mp4"
    ancho, alto = (ANCHO_MISION, ALTO_MISION) if args.mision_completa else (ANCHO, ALTO)
    frecuencia = "5" if args.mision_completa else "5/2"
    cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo",
           "-pixel_format", "rgb24", "-video_size", f"{ancho}x{alto}", "-framerate", frecuencia,
           "-i", "-", "-vf", "fps=25", "-c:v", "libx264", "-preset", "fast",
           "-crf", "19", "-pix_fmt", "yuv420p", "-threads", "4", "-movflags", "+faststart",
           str(provisional)]
    try:
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proceso:
            try:
                emitir(args, proceso.stdin)
            finally:
                proceso.stdin.close()
            if proceso.wait() != 0:
                raise RuntimeError("No se pudo codificar el MP4.")
        provisional.replace(destino)
    except Exception:
        provisional.unlink(missing_ok=True)
        raise


if __name__ == "__main__":
    main()
