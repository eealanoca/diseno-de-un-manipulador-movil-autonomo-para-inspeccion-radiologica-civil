"""Monta la reproducción de Gazebo y el diagnóstico de trayectorias del JS6300."""

import argparse
import json
from pathlib import Path
import re
import subprocess
from tempfile import NamedTemporaryFile

from matplotlib import colormaps
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.interpolate import RegularGridInterpolator
from scipy.spatial.transform import Rotation


ANCHO, ALTO = 1600, 960
FONDO, TINTA, SECUNDARIO = "#f4f5f6", "#142b3b", "#426071"
BLANCO, BORDE, REJILLA = "#ffffff", "#b1c1ca", "#d7e3e9"
COLORES = {
    "consigna": "#c14c12",
    "posible": "#176899",
    "obstaculo": "#6b747b",
    "dosis": "#a77a23",
    "sin_permiso": "#73858d",
}
COMPONENTES = {
    "logica_5V": "lógica de 5 V", "adaptador_can": "adaptador CAN",
    "driver_pinza": "accionamiento de pinza", "camara": "cámara",
    "lidar": "LiDAR",
}
FUENTES = Path("/usr/share/fonts/truetype/msttcorefonts")
PALETA = colormaps["cividis"]
REMUESTREO = getattr(Image, "Resampling", Image).LANCZOS
PLANTA = (600, 420)
RECUADRO_PLANTA = (555, 134, 1570, 844)


def fuente(tamano, negrita=False):
    nombre = "timesbd.ttf" if negrita else "Times_New_Roman.ttf"
    alternativa = "LiberationSerif-Bold.ttf" if negrita else "LiberationSerif-Regular.ttf"
    ruta = FUENTES / nombre
    if not ruta.is_file():
        ruta = Path("/usr/share/fonts/truetype/liberation2") / alternativa
    return ImageFont.truetype(str(ruta), tamano)


TITULO = fuente(39, True)
ENCABEZADO = fuente(23, True)
TEXTO = fuente(20)
TEXTO_FUERTE = fuente(20, True)
NOTA = fuente(17)


def numero(valor, n=2):
    if valor is None or not np.isfinite(valor):
        return "—"
    return f"{valor:.{n}f}".replace(".", ",")


def ajustar(dibujo, texto, ancho, letra):
    """Acorta un rótulo de una línea si excede su espacio."""
    visible = texto
    while visible and dibujo.textlength(visible, font=letra) > ancho:
        visible = visible[:-1]
    if visible == texto:
        return texto
    while visible and dibujo.textlength(visible + "…", font=letra) > ancho:
        visible = visible[:-1]
    return visible.rstrip() + "…"


def titulo_panel(dibujo, xy, ancho, titulo, sello):
    x, y = xy
    dibujo.text((x, y), titulo, fill=TINTA, font=ENCABEZADO)
    dibujo.text((x + ancho, y + 3), f"t = {numero(sello, 2)} s", fill=SECUNDARIO,
                font=NOTA, anchor="ra")


def guardar_panel(lienzo, imagen, caja, fondo=BLANCO):
    x, y, X, Y = caja
    ImageDraw.Draw(lienzo).rectangle((x, y, X, Y), fill=fondo, outline=BORDE)
    ancho, alto = X - x - 1, Y - y - 1
    escala = min(ancho / imagen.width, alto / imagen.height)
    dimensiones = (round(imagen.width * escala), round(imagen.height * escala))
    marco = imagen.resize(dimensiones, REMUESTREO)
    lienzo.paste(marco, (x + 1 + (ancho - marco.width) // 2, y + 1 + (alto - marco.height) // 2))


def leer_captura(capturas, nombre, cuadro):
    with Image.open(capturas / f"{nombre}_{cuadro['numero']}.png") as imagen:
        return imagen.convert("RGB")


def metros_por_pix(z):
    return (40 - z) * 2 * np.tan(.50 / 2) / PLANTA[0]


def mundo_a_planta(xy, z=.04):
    escala = metros_por_pix(z)
    nativo = (np.asarray(xy) - (7.10, 6.70)) / (escala, -escala) + (300, 210)
    x, y, X, Y = RECUADRO_PLANTA
    return nativo * ((X - x - 1) / PLANTA[0], (Y - y - 1) / PLANTA[1]) + (x + 1, y + 1)


def mundo_a_perspectiva(xyz):
    posicion = np.array([11.35, 3.45, 8.30])
    rotacion = Rotation.from_euler("xyz", [0, 1.061, 2.235])
    profundidad, lateral, vertical = rotacion.inv().apply(np.asarray(xyz) - posicion)
    if profundidad <= .1:
        return None
    focal = 300 / np.tan(.86 / 2)
    u = 300 - focal * lateral / profundidad
    v = 210 - focal * vertical / profundidad
    return (u, v) if 10 <= u < 590 and 10 <= v < 410 else None


def campo_planta(path):
    """Proyección de la capa aérea OpenMC a 0,80 m en la planta nativa M13–M18."""
    paso = metros_por_pix(.80)
    x = 7.10 + (np.arange(PLANTA[0]) + .5 - 300) * paso
    y = 6.70 - (np.arange(PLANTA[1]) + .5 - 210) * paso
    xx, yy = np.meshgrid(x, y)
    with np.load(path) as datos:
        tasa = RegularGridInterpolator(
            [datos[k] for k in ("x_m", "y_m", "z_m")], datos["log_visual"],
            bounds_error=False, fill_value=np.nan,
        )((xx, yy, np.full_like(xx, .80)))
    visible = np.isfinite(tasa) & (tasa >= 1.)
    escala = np.clip(np.nan_to_num((tasa - 1.) / 3.), 0., 1.)
    color = PALETA(escala)
    color[:, :, 3] = np.where(visible, .21 + .39 * escala, 0.)
    return Image.fromarray(np.uint8(color * 255), "RGBA")


def trazo(dibujo, puntos, color, ancho, fondo=None):
    if len(puntos) < 2:
        return
    polilinea = [tuple(punto) for punto in puntos]
    if fondo:
        dibujo.line(polilinea, width=ancho + 3, fill=fondo, joint="curve")
    dibujo.line(polilinea, width=ancho, fill=color, joint="curve")


def linea_discontinua(dibujo, puntos, color, ancho, marca=8, espacio=5):
    """Traza marcas en píxeles a lo largo de toda la polilínea."""
    if len(puntos) < 2:
        return
    longitud = marca + espacio
    avance = 0.
    for a, b in zip(puntos[:-1], puntos[1:]):
        delta = b - a
        distancia = float(np.linalg.norm(delta))
        if distancia <= 1.e-6:
            continue
        recorrido = 0.
        while recorrido < distancia - 1.e-7:
            hasta = marca if avance < marca else longitud
            tramo = min(distancia - recorrido, hasta - avance)
            if avance < marca:
                ini = tuple(a + delta * recorrido / distancia)
                fin = tuple(a + delta * (recorrido + tramo) / distancia)
                dibujo.line((ini, fin), fill=color, width=ancho)
            recorrido += tramo
            avance = (avance + tramo) % longitud


def leyenda_radiacion(lienzo):
    x, y = 570, 733
    dibujo = ImageDraw.Draw(lienzo)
    dibujo.rounded_rectangle((x, y, x + 276, y + 94), 7, fill=BLANCO, outline=BORDE)
    dibujo.text((x + 10, y + 6), "Tasa de dosis OpenMC", fill=TINTA, font=TEXTO_FUERTE)
    for k in range(252):
        color = tuple(int(c * 255) for c in PALETA(k / 251)[:3])
        dibujo.line((x + 12 + k, y + 37, x + 12 + k, y + 50), fill=color)
    for pos, nota in ((0, "10"), (84, "100"), (168, "1 000"), (251, "10 000")):
        dibujo.line((x + 12 + pos, y + 51, x + 12 + pos, y + 55), fill=TINTA)
        ancla = "la" if pos == 0 else "ra" if pos == 251 else "ma"
        dibujo.text((x + 12 + pos, y + 58), nota, fill=TINTA, font=NOTA, anchor=ancla)
    dibujo.text((x + 12, y + 74), "0,80 m · Gy(Si)/h · escala logarítmica", fill=SECUNDARIO, font=NOTA)


def leyenda_trayectorias(lienzo):
    x, y = 1271, 733
    dibujo = ImageDraw.Draw(lienzo)
    dibujo.rounded_rectangle((x, y, x + 285, y + 94), 7, fill=BLANCO, outline=BORDE)
    entradas = (
        (TINTA, "Recorrido ejecutado", False),
        (COLORES["posible"], "Alternativa admisible", False),
        (COLORES["consigna"], "Consigna ROS 2", False),
        (COLORES["dosis"], "Presupuesto de dosis excedido", True),
        (COLORES["obstaculo"], "Obstáculo o datos insuficientes", True),
    )
    for j, (color, titulo, discontinua) in enumerate(entradas):
        yy = y + 11 + 17 * j
        puntos = np.array([(x + 10, yy), (x + 36, yy)])
        if discontinua:
            linea_discontinua(dibujo, puntos, color, 2, 5, 4)
        else:
            trazo(dibujo, puntos, color, 3)
        dibujo.text((x + 44, yy - 7), titulo, fill=TINTA, font=NOTA)


def dibujar_perspectiva(lienzo, imagen, cuadro):
    # La toma nativa encuadra el bastidor. El robot entra y sale de su campo visual.
    px, py = cuadro.get("pose_perspectiva", (cuadro["x_m"], cuadro["y_m"]))[:2]
    q = mundo_a_perspectiva((px, py, .34))
    x, y = 1272, 144
    ancho, alto = 286, 221
    dibujo = ImageDraw.Draw(lienzo)
    dibujo.rounded_rectangle((x, y, x + ancho, y + alto), radius=7, fill=BLANCO, outline=BORDE)
    dibujo.text((x + 10, y + 5), "Perspectiva del bastidor", fill=TINTA, font=NOTA)
    dibujo.text((x + ancho - 9, y + 5), f"{numero(cuadro['t_perspectiva_s'], 2)} s", fill=SECUNDARIO,
                font=NOTA, anchor="ra")
    miniatura = imagen.resize((273, 191), REMUESTREO)
    lienzo.paste(miniatura, (x + 6, y + 24))
    if q is None:
        return
    u, v = (round(coordenada) for coordenada in q)
    cerca = np.asarray(imagen.crop((u - 17, v - 17, u + 17, v + 17)), dtype=float)
    r, g, b = cerca.transpose(2, 0, 1)
    chasis_visible = (r > 90) & (r > 1.12 * g) & (g > 1.16 * b) & (r - b > 35)
    if np.count_nonzero(chasis_visible) > 12:
        u, v = x + 6 + q[0] * 273 / PLANTA[0], y + 24 + q[1] * 191 / PLANTA[1]
        dibujo.ellipse((u - 8, v - 8, u + 8, v + 8), outline=BLANCO, width=2)


def dibujar_planta(lienzo, capturas, capa, cuadro):
    planta = leer_captura(capturas, "planta", cuadro)
    perspectiva = leer_captura(capturas, "perspectiva", cuadro)
    fusion = Image.alpha_composite(planta.convert("RGBA"), capa).convert("RGB")
    guardar_panel(lienzo, fusion, RECUADRO_PLANTA)
    dibujo = ImageDraw.Draw(lienzo)
    if cuadro["historia"]:
        trazo(dibujo, mundo_a_planta(cuadro["historia"]), TINTA, 4, BLANCO)
    for arco in sorted(cuadro["arcos"], key=lambda arco: arco["tipo"] == "consigna"):
        if len(arco["xy"]) < 2:
            continue
        puntos = mundo_a_planta(arco["xy"])
        tipo = arco["tipo"]
        if tipo == "consigna":
            trazo(dibujo, puntos, COLORES[tipo], 5, BLANCO)
        elif tipo == "posible":
            trazo(dibujo, puntos, COLORES[tipo], 3)
        else:
            linea_discontinua(dibujo, puntos, COLORES[tipo], 3)

    px, py, yaw = cuadro.get("pose_planta", (cuadro["x_m"], cuadro["y_m"], cuadro["yaw_rad"]))
    origen = np.array([px, py])
    x, y = mundo_a_planta(origen, z=.34)
    punta = mundo_a_planta(origen + np.array([np.cos(yaw), np.sin(yaw)]) * .40, z=.34)
    dibujo.ellipse((x - 11, y - 11, x + 11, y + 11), outline=BLANCO, width=4)
    dibujo.ellipse((x - 10, y - 10, x + 10, y + 10), outline=TINTA, width=2)
    trazo(dibujo, [(x, y), punta], TINTA, 2, BLANCO)
    dibujar_perspectiva(lienzo, perspectiva, cuadro)
    leyenda_radiacion(lienzo)
    leyenda_trayectorias(lienzo)


def dibujar_lidar(lienzo, cuadro, caja):
    x, y, X, Y = caja
    dibujo = ImageDraw.Draw(lienzo)
    dibujo.rectangle(caja, fill=BLANCO, outline=BORDE)
    rangos = np.asarray(cuadro["rangos_m"], dtype=float)
    if rangos.shape != (91,):
        raise ValueError("Se esperan 91 rayos LiDAR por cuadro.")
    angular = np.deg2rad(np.linspace(-75, 75, 91))
    origen = np.array([(x + X) / 2, Y - 37.])
    escala = min((X - x - 38) / 8, (Y - y - 72) / 4)
    for r in range(1, 5):
        q = r * escala
        uv = (*tuple(origen - q), *tuple(origen + q))
        dibujo.arc(uv, 195, 345, fill=REJILLA, width=2)
        dibujo.text((origen[0] + 7, origen[1] - q - 17), f"{r} m", font=NOTA, fill=SECUNDARIO)
    for a in (-75, -11.67, 11.67, 75):
        theta = np.deg2rad(a)
        extremo = origen - 4 * escala * np.array([np.sin(theta), np.cos(theta)])
        dibujo.line((*origen, *extremo), fill=REJILLA, width=2)
    for j, (r, a) in enumerate(zip(rangos, angular)):
        if not np.isfinite(r) or not .04 <= r < 4.:
            continue
        u, v = origen - r * escala * np.array([np.sin(a), np.cos(a)])
        color = COLORES["consigna"] if 39 <= j <= 53 else COLORES["posible"]
        dibujo.ellipse((u - 2.6, v - 2.6, u + 2.6, v + 2.6), fill=color)
    u, v = origen
    dibujo.polygon([(u, v - 13), (u - 8, v + 4), (u + 8, v + 4)], fill=TINTA)
    dibujo.text((x + 15, y + 10), f"Distancia mínima frontal  {numero(cuadro['frente_m'], 2)} m",
                font=TEXTO_FUERTE, fill=TINTA)
    dibujo.text((x + 15, Y - 25), "Sector frontal en naranja · ángulos en el marco LiDAR", font=NOTA,
                fill=SECUNDARIO)


def pie(lienzo, cuadro):
    dibujo = ImageDraw.Draw(lienzo)
    dibujo.line((30, 862, 1570, 862), fill=BORDE, width=2)
    motivo = cuadro["decision"]
    lectura = cuadro["lectura_Sv_h"]
    instrumento = cuadro["estado_lectura"].replace("_", " ")
    tasa_virtual = cuadro.get("tasa_virtual_Gy_s")
    nombre_medicion = "Dosímetro"
    if lectura is not None and np.isfinite(lectura):
        instrumento = f"{numero(lectura, 2)} Sv/h  ·  {instrumento}"
    elif instrumento == "virtual" and tasa_virtual is not None and np.isfinite(tasa_virtual):
        nombre_medicion = "Sonda virtual"
        instrumento = f"{numero(tasa_virtual, 4)} Gy(Si)/s"
    pieza = cuadro["componente"] or "—"
    pieza = COMPONENTES.get(pieza, pieza.replace("_", " "))
    dosis = numero(cuadro["dosis_Gy"], 3)
    reserva = numero(cuadro["reserva_Gy"], 3)
    limite = numero(cuadro["limite_Gy"], 3)
    velocidad = numero(cuadro["v_m_s"], 2)
    dibujo.text((30, 873), ajustar(dibujo, motivo, 590, ENCABEZADO), fill=TINTA, font=ENCABEZADO)
    dibujo.text((30, 906), f"{nombre_medicion}  {instrumento}", fill=SECUNDARIO, font=TEXTO)
    dibujo.text((615, 876), f"Componente limitante: {pieza}", fill=TINTA, font=TEXTO_FUERTE)
    dibujo.text((615, 906), f"Dosis {dosis}  ·  Reserva {reserva}  ·  Límite {limite} Gy(Si)",
                fill=SECUNDARIO, font=TEXTO)
    dibujo.text((1570, 875), f"{velocidad} m/s    ·    carga 2,00 kg", fill=TINTA,
                font=TEXTO_FUERTE, anchor="ra")
    umbral_avance = cuadro.get("umbral_avance")
    utilizacion = cuadro.get("utilizacion")
    if umbral_avance is not None and np.isfinite(umbral_avance) and umbral_avance > 1:
        dibujo.text((1570, 906), f"Previsión de avance  {numero(100 * umbral_avance, 1)} %",
                    fill=COLORES["consigna"], font=TEXTO_FUERTE, anchor="ra")
    elif utilizacion is not None and np.isfinite(utilizacion):
        dibujo.text((1570, 906), f"Utilización prevista  {numero(100 * utilizacion, 1)} %",
                    fill=SECUNDARIO, font=TEXTO, anchor="ra")


def montar_cuadro(caso, cuadro, capa):
    lienzo = Image.new("RGB", (ANCHO, ALTO), FONDO)
    dibujo = ImageDraw.Draw(lienzo)
    dibujo.text((30, 17), "AETHER", fill=TINTA, font=TITULO)
    dibujo.text((205, 24), "Navegación del JS6300", fill=TINTA, font=ENCABEZADO)
    dibujo.text((206, 53), "Gazebo Harmonic · ROS 2", fill=SECUNDARIO, font=NOTA)
    dibujo.text((1570, 22), caso["nombre"], fill=TINTA, font=ENCABEZADO, anchor="ra")
    dibujo.text((1570, 53), f"Tiempo de control  {numero(cuadro['t_s'], 2)} s",
                fill=SECUNDARIO, font=NOTA, anchor="ra")
    dibujo.line((30, 86, 1570, 86), fill=BORDE, width=2)

    capturas = Path(caso["directorio"]) / "capturas"
    titulo_panel(dibujo, (30, 101), 503, "Cámara frontal de Gazebo", cuadro["t_frontal_s"])
    frontal = leer_captura(capturas, "frontal", cuadro)
    guardar_panel(lienzo, frontal, (30, 134, 533, 437), fondo="#10212c")
    titulo_panel(dibujo, (30, 453), 503, "Barrido LiDAR de Gazebo", cuadro["t_lidar_s"])
    dibujar_lidar(lienzo, cuadro, (30, 486, 533, 844))
    titulo_panel(dibujo, (555, 101), 1015, "Vista superior de Gazebo y decisión de movimiento", cuadro["t_planta_s"])
    dibujar_planta(lienzo, capturas, capa, cuadro)
    pie(lienzo, cuadro)
    return lienzo


def grabar(datos, salida, fotogramas):
    capa = campo_planta(Path(datos["campo_visual"]))
    escenarios = datos["escenarios"]
    if not escenarios or any(not caso["cuadros"] for caso in escenarios):
        raise ValueError("Cada escenario debe contener cuadros nativos archivados.")
    if fotogramas:
        fotogramas.mkdir(parents=True, exist_ok=True)
    salida.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=salida.parent, suffix=".mp4", delete=False) as tmp:
        provisional = Path(tmp.name)
    comando = [
        "ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pixel_format", "rgb24",
        "-video_size", f"{ANCHO}x{ALTO}", "-framerate", "5", "-i", "-", "-vf", "fps=25",
        "-c:v", "libx264", "-preset", "veryfast", "-crf", "19", "-threads", "3",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(provisional),
    ]
    cuadros = 0
    try:
        with subprocess.Popen(comando, stdin=subprocess.PIPE) as codificador:
            for caso in escenarios:
                hitos = caso.get("hitos", {})
                for cuadro in caso["cuadros"]:
                    imagen = montar_cuadro(caso, cuadro, capa)
                    if fotogramas:
                        for nombre, identificador in hitos.items():
                            if identificador == cuadro["numero"]:
                                if not re.fullmatch(r"[a-zA-Z0-9_-]+(?:\.png)?", nombre):
                                    raise ValueError(f"Nombre de fotograma inválido: {nombre}")
                                imagen.save(fotogramas / Path(nombre).with_suffix(".png"))
                    codificador.stdin.write(imagen.tobytes())
                    cuadros += 1
            codificador.stdin.close()
            if codificador.wait() != 0:
                raise RuntimeError("FFmpeg no pudo codificar la reproducción.")
        provisional.replace(salida)
    finally:
        provisional.unlink(missing_ok=True)
    print(f"{cuadros} cuadros de Gazebo. Reproducción a 25 fps: {salida}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("entrada", type=Path)
    parser.add_argument("video", type=Path)
    parser.add_argument("--fotogramas", type=Path)
    args = parser.parse_args()
    datos = json.loads(args.entrada.read_text(encoding="utf-8"))
    grabar(datos, args.video, args.fotogramas)


if __name__ == "__main__":
    main()
