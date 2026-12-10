"""Monta la misión JS6300 con cámara, nube frontal y vectores de navegación."""

import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps

from cajas_render import CAJA_COLOR, RUTA_ANTERIOR_COLOR, cajas_en_base
from decision_3d import DecisionView, colores_radiacion
from nube import CAMPO_HORIZONTAL_DEG, RANGO_M, SIN_RETORNO, ImagenRango, cargar, color_rango
from obstaculos import detectar
from replanificaciones import cambios_registrados, evento_visible
from superficie import SuperficieLidar

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m20"))
from video import CASOS, preparar_caso


ANCHO, ALTO = 1728, 1000
FONDO = "#edf2f4"
PAPEL = "#ffffff"
TINTA = "#142a39"
SECUNDARIO = "#426075"
BORDE = "#bdced7"
LANCZOS = getattr(Image, "Resampling", Image).LANCZOS
FUENTES = (Path("/usr/share/fonts/truetype/msttcorefonts"),
           Path("/usr/share/fonts/truetype/liberation2"))
ARCHIVOS_FUENTE = (("Times_New_Roman.ttf", "LiberationSerif-Regular.ttf"),
                   ("Times_New_Roman_Bold.ttf", "LiberationSerif-Bold.ttf"))


def fuente(tamano, negrita=False):
    for directorio, archivo in zip(FUENTES, ARCHIVOS_FUENTE[negrita]):
        ruta = directorio / archivo
        if ruta.is_file():
            return ImageFont.truetype(str(ruta), tamano)
    return ImageFont.load_default()


TITULO = fuente(35, True)
SECCION = fuente(25, True)
TEXTO = fuente(24)
DATO = fuente(27, True)
CONDICION = fuente(21)
NOTA = fuente(19)
CAJA = fuente(20, True)
SUPERINDICE = fuente(12)


def dec(valor, decimales):
    if valor is None:
        return "—"
    return f"{round(valor, decimales) + 0.:.{decimales}f}".replace(".", ",")


def etiqueta(dibujo, xy, texto, font=TEXTO, color=TINTA, ancla=None):
    dibujo.text(xy, texto, font=font, fill=color, anchor=ancla)


def borde(dibujo, xy):
    dibujo.rounded_rectangle(xy, radius=10, fill=PAPEL, outline=BORDE, width=1)


def escala_lidar(dibujo, x, y):
    etiqueta(dibujo, (x, y), "Rango [m]", NOTA, SECUNDARIO, "la")
    inicio, ancho = x + 96, 190
    for i, color in enumerate(color_rango(np.linspace(0., RANGO_M[1], ancho))):
        dibujo.line((inicio + i, y + 6, inicio + i, y + 15), fill=tuple(color), width=1)
    for valor in (0, 2, 4, 6, 8):
        posicion = inicio + round(valor * (ancho - 1) / RANGO_M[1])
        dibujo.line((posicion, y + 15, posicion, y + 20), fill=SECUNDARIO, width=1)
        etiqueta(dibujo, (posicion, y + 23), str(valor),
                 NOTA, SECUNDARIO, "mt")


def escala_gamma(dibujo):
    etiqueta(dibujo, (506, 112), "OpenMC a 0,80 m  ·  Tasa [Gy(Si)/h]", CONDICION, SECUNDARIO)
    inicio, ancho = 884, 184
    for i, tono in enumerate(colores_radiacion(np.linspace(1., 4., ancho))):
        dibujo.line((inicio + i, 114, inicio + i, 120), fill=tuple(tono))
    for i, exponente in enumerate(range(1, 5)):
        posicion = inicio + round(i * (ancho - 1) / 3)
        etiqueta(dibujo, (posicion, 122), "10", NOTA, SECUNDARIO, "mt")
        if exponente > 1:
            etiqueta(dibujo, (posicion + 10, 121), str(exponente), SUPERINDICE, SECUNDARIO, "lt")


def leyenda_vector(dibujo, x, y, color, texto, discontinua=False):
    for ini, fin in ((0, 13), (20, 33)) if discontinua else ((0, 33),):
        dibujo.line((x + ini, y, x + fin, y), fill=color, width=4)
    etiqueta(dibujo, (x + 42, y), texto, NOTA, TINTA, "lm")


def montar(caso, cuadro, vista, proyector, superficie, pose_lidar, xyz, t_nube):
    imagen = Image.new("RGB", (ANCHO, ALTO), FONDO)
    d = ImageDraw.Draw(imagen)
    etiqueta(d, (24, 17), "AETHER  /  Navegación en el JS6300", TITULO)
    etiqueta(d, (26, 58), caso["nombre"] + "  ·  Carga de 2 kg", TEXTO, SECUNDARIO)
    etiqueta(d, (1702, 30), f"Tiempo de misión   {dec(cuadro['t_s'], 1)} s", DATO, TINTA, "ra")
    etiqueta(d, (1702, 64), "Gazebo Harmonic  ·  ROS 2 Jazzy  ·  Simulink",
             CONDICION, SECUNDARIO, "ra")

    borde(d, (24, 97, 1100, 855))
    etiqueta(d, (40, 109), "Perspectiva 3D y maniobras", SECCION)
    escala_gamma(d)
    escena = vista.render(cuadro, cuadro["historia"], 1050, 659)
    imagen.paste(escena, (37, 143))
    evento = cuadro.get("evento")
    if evento:
        d.rounded_rectangle((49, 158, 384, 222), radius=6, fill="#112638", outline="#849dac")
        etiqueta(d, (62, 165), evento["etiqueta"], CONDICION, PAPEL)
        texto = f"Ruta anterior {dec(evento['t_anterior_s'], 1)} s  →  elegida {dec(evento['t_s'], 1)} s"
        etiqueta(d, (62, 194), texto, NOTA, "#d7e3eb")
    leyenda_vector(d, 45, 829, "#0786e8", "Abanico diagnóstico")
    leyenda_vector(d, 271, 829, "#ea5b13", "Orden aplicada")
    leyenda_vector(d, 459, 829, "#e79d59", "Ruta elegida", True)
    leyenda_vector(d, 623, 829, RUTA_ANTERIOR_COLOR, "Ruta anterior", True)
    leyenda_vector(d, 794, 829, "#314c60", "Recorrido")
    leyenda_vector(d, 931, 829, CAJA_COLOR, "Caja LiDAR")

    borde(d, (1115, 97, 1704, 460))
    etiqueta(d, (1130, 108), "Cámara frontal", SECCION)
    etiqueta(d, (1688, 116), f"{dec(cuadro['t_frontal_s'], 2)} s", NOTA, SECUNDARIO, "ra")
    archivo = Path(caso["directorio"]) / f"capturas/frontal_{cuadro['numero']}.png"
    with Image.open(archivo) as captura:
        rgb = ImageOps.contain(captura.convert("RGB"), (562, 306), LANCZOS)
    d.rectangle((1128, 143, 1690, 448), fill="#102334")
    imagen.paste(rgb, (1128 + (562 - rgb.width) // 2, 143 + (306 - rgb.height) // 2))

    borde(d, (1115, 471, 1704, 855))
    etiqueta(d, (1130, 482), "LiDAR 3D · Vista de conducción", SECCION)
    etiqueta(d, (1688, 490), f"{dec(t_nube, 2)} s", NOTA, SECUNDARIO, "ra")
    rango, total = proyector.proyectar(xyz)
    visibles = int(np.isfinite(rango).sum())
    ruta = next((a["xy"] for a in cuadro["arcos"] if a["tipo"] == "consigna"), ())
    x, y, z, roll, pitch, rumbo = pose_lidar
    c, s = np.cos(rumbo), np.sin(rumbo)
    rotacion_xy = np.array([[c, -s], [s, c]])
    ruta_local = (np.asarray(ruta) - (x, y)) @ rotacion_xy if ruta else None
    ruta_previa = (np.asarray(evento["ruta_anterior"]) - (x, y)) @ rotacion_xy if evento else None
    cajas_locales = cajas_en_base(cuadro["cajas"], pose_lidar)
    escena, caras = superficie.render(xyz, ruta_local, caso["radio_base"], cajas=cajas_locales,
                                       ruta_anterior=ruta_previa, fuente=CAJA)
    imagen.paste(escena, (1128, 517))
    foto_rango = Image.fromarray(color_rango(rango), mode="RGB")
    recuadro = foto_rango.resize((159, 80), LANCZOS)
    d.rectangle((1518, 523, 1684, 633), fill="#172433", outline="#728292")
    etiqueta(d, (1524, 526), "Profundidad frontal", NOTA, "#f3f5f5")
    imagen.paste(recuadro, (1522, 549))
    escala_lidar(d, 1130, 806)
    if cajas_locales:
        d.rounded_rectangle((1136, 526, 1318, 554), radius=4, fill="#172433", outline="#75889d")
        etiqueta(d, (1145, 529), f"Cajas confirmadas  {len(cajas_locales)}", NOTA, "#fff0f8")
    d.rectangle((1451, 810, 1464, 823), fill=SIN_RETORNO, outline=BORDE)
    etiqueta(d, (1473, 806), "Sin retorno", NOTA, SECUNDARIO)
    etiqueta(d, (1688, 806), f"{dec(100 * visibles / rango.size, 1)} % válido",
             NOTA, SECUNDARIO, "ra")

    borde(d, (24, 868, 1704, 981))
    uso = cuadro["utilizacion"]
    if cuadro["motivo"] == "reserva_insuficiente" and cuadro["umbral_avance"] is not None:
        uso = cuadro["umbral_avance"]
    valores = (
        (42, "Decisión del supervisor ROS 2", cuadro["decision"]),
        (715, "Sonda gamma [Sv/h]", dec(cuadro["lectura_Sv_h"], 3)),
        (1007, "Previsión del presupuesto", dec(100 * uso if uso is not None else None, 1) + " %" if uso is not None else "—"),
        (1362, "Orden v [m/s]  /  ω [rad/s]", f"{dec(cuadro['v_m_s'], 2)}  /  {dec(cuadro['w_rad_s'], 2)}"),
    )
    for x, nombre, valor in valores:
        etiqueta(d, (x, 882), nombre, CONDICION, SECUNDARIO)
        etiqueta(d, (x, 912), valor, DATO)
    componente = cuadro["componente"].replace("_", " ").capitalize() if cuadro["componente"] else ""
    dosis = dec(cuadro["dosis_Gy"], 3)
    reserva = dec(cuadro["reserva_Gy"], 3)
    limite = dec(cuadro["limite_Gy"], 2)
    nota = "Profundidad LiDAR a partir de los retornos 3D de Gazebo."
    if componente:
        nota += f"   {componente} · acumulada {dosis}  /  reserva {reserva}  /  presupuesto {limite} Gy(Si)"
    etiqueta(d, (42, 952), nota, NOTA, SECUNDARIO)
    return imagen, total, visibles, caras


def serie_nativa(carpeta, originales):
    config = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
    archivo_nubes = carpeta / "barridos_ros_xyz.bin"
    sellos_ns, xyz = cargar(archivo_nubes, config["haz_horizontal"], config["haz_vertical"])
    frecuencia = config["frecuencia_Hz"]
    tiempo_nube = sellos_ns / 1.e9
    if len(tiempo_nube) < 2 or np.diff(tiempo_nube).max() > 1.5 / frecuencia:
        raise ValueError(f"Cadencia de nube no continua en {carpeta.name}")
    info = (carpeta / "formato_ros.txt").read_text(encoding="utf-8")
    if (f"nubes_recibidas: {len(xyz)}\n" not in info
            or "frame_id: lidar_link\n" not in info):
        raise ValueError(f"Contador o marco de PointCloud2 incompatible en {carpeta.name}")
    with (originales / "registro_ros_m17.csv").open(newline="", encoding="utf-8") as tabla:
        control = {round(float(f["t_s"]), 5): f for f in csv.DictReader(tabla)}
    poses = np.loadtxt(carpeta / "poses_gazebo.csv", delimiter=",", skiprows=1)
    pose_lidar = np.column_stack([np.interp(tiempo_nube, poses[:, 0], poses[:, j]) for j in range(1, 7)])
    return tiempo_nube, xyz, control, ImagenRango(config, 562, 282), SuperficieLidar(config, 562, 282), pose_lidar


def asociar(tiempo_nube, t_rgb):
    derecha = int(np.searchsorted(tiempo_nube, t_rgb))
    candidatas = range(max(0, derecha - 1), min(len(tiempo_nube), derecha + 1))
    i = min(candidatas, key=lambda j: (round(abs(tiempo_nube[j] - t_rgb), 8), j))
    diferencia = abs(tiempo_nube[i] - t_rgb)
    if diferencia > .151:
        raise ValueError(f"Captura RGB sin nube a ±0,15 s: RGB={t_rgb:.3f} s, nube={tiempo_nube[i]:.3f} s")
    return i, diferencia


def montar_comparacion(fotogramas):
    panel = (37, 143, 1087, 802)
    imagen = Image.new("RGB", (1516, 520), FONDO)
    dibujo = ImageDraw.Draw(imagen)
    for i, momento in enumerate(("anterior", "elegida")):
        titulo = {"anterior": "Ruta anterior", "elegida": "Ruta elegida por ROS 2"}[momento]
        fotograma, tiempo = fotogramas[momento]
        x = 8 + i * 758
        etiqueta(dibujo, (x + 8, 11), f"{titulo}  ·  {dec(tiempo, 1)} s", SECCION)
        vista = fotograma.crop(panel).resize((742, 465), LANCZOS)
        imagen.paste(vista, (x, 46))
    return imagen


def emitir(args, codificador):
    campos = ("caso", "captura", "t_control_s", "t_rgb_s", "t_lidar_s", "desfase_s",
              "retornos_validos", "pixeles_con_rango", "caras_visibles", "cajas_confirmadas", "t_replan_s")
    todos, registros, fotogramas = {}, {}, {}
    with (args.salida / "sellos_video.csv").open("w", encoding="utf-8", newline="") as archivo:
        informe = csv.DictWriter(archivo, fieldnames=campos)
        informe.writeheader()
        for caso_id in args.caso or CASOS:
            directorio = args.m20 / caso_id
            caso = preparar_caso(args.m20, caso_id)
            tiempo_nube, xyz, control, proyector, superficie, poses = serie_nativa(args.salida / caso_id, directorio)
            detecciones = detectar(directorio, args.salida / caso_id, tiempo_nube, xyz)
            cambios = cambios_registrados(control)
            registros[caso_id] = dict(eventos=cambios, deteccion=detecciones["resumen"])
            bitacora = {"tiempos_s": tiempo_nube.tolist(), "cuadros": detecciones["cuadros"]}
            (args.salida / caso_id / "cajas_3d.json").write_text(
                json.dumps(bitacora, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")
            config_m20 = json.loads((directorio / "parametros.json").read_text(encoding="utf-8"))
            caso["radio_base"] = config_m20["m20"]["radio_circunscrito_base_m"]
            vista = DecisionView(directorio)
            cuadros = caso["cuadros"]
            principal = caso["hitos"][caso_id]
            primer_cambio = cambios[0] if cambios else None
            if caso_id == "obstaculos_alternos" and primer_cambio is not None:
                principal = min(cuadros, key=lambda c: abs(c["t_s"] - primer_cambio["t_s"] - 2.2))["numero"]
                previa = max((c["numero"] for c in cuadros if c["t_s"] < primer_cambio["t_s"]), default=None)
                siguiente = next((c["numero"] for c in cuadros if c["t_s"] >= primer_cambio["t_s"]), None)
            else:
                previa = siguiente = None
            hitos_inspeccion = [c for c in cuadros if c["modo"] == "inspeccion"]
            destacado_inspeccion = max(
                hitos_inspeccion,
                key=lambda c: int(control[round(c["t_s"], 5)]["pixeles"]),
                default=None,
            )
            inspeccion = destacado_inspeccion["numero"] if destacado_inspeccion is not None else None
            desfases, visibles_caso = [], []
            for cuadro in cuadros:
                capt = cuadro["numero"]
                comparacion = capt in (previa, siguiente)
                if args.solo_figuras and capt not in (principal, inspeccion) and not comparacion:
                    continue
                datos_control = control[round(cuadro["t_s"], 5)]
                cuadro["w_rad_s"] = float(datos_control["w_rad_s"])
                cuadro["z_m"] = float(datos_control["z_m"])
                indice, desfase = asociar(tiempo_nube, cuadro["t_frontal_s"])
                t_lidar = tiempo_nube[indice]
                cuadro["cajas"] = detecciones["cuadros"][indice]
                cuadro["evento"] = evento_visible(cambios, cuadro["t_s"])
                lienzo, retornos, visibles, caras = montar(
                    caso, cuadro, vista, proyector, superficie, poses[indice], xyz[indice], t_lidar)
                if codificador:
                    codificador.write(lienzo.tobytes())
                if comparacion:
                    momento = "anterior" if capt == previa else "elegida"
                    fotogramas[momento] = lienzo, cuadro["t_s"]
                if capt == principal:
                    lienzo.save(args.salida / f"{caso_id}.png", optimize=True)
                if inspeccion is not None and capt == inspeccion and caso_id == "obstaculos_alternos":
                    lienzo.save(args.salida / "inspeccion_bastidor.png", optimize=True)
                informe.writerow(dict(zip(campos, (caso_id, capt, cuadro["t_s"], cuadro["t_frontal_s"],
                                                      t_lidar, round(desfase, 7), retornos, visibles, caras,
                                                      len(cuadro["cajas"]), (cuadro["evento"] or {}).get("t_s", "")))))
                desfases.append(desfase)
                visibles_caso.append(visibles)
            todos[caso_id] = dict(nubes_ros_2=len(tiempo_nube), capturas_de_video=len(desfases),
                                 t_nube_inicial_s=float(tiempo_nube[0]),
                                 t_nube_final_s=float(tiempo_nube[-1]),
                                 intervalo_nube_max_s=round(float(np.diff(tiempo_nube).max()), 7),
                                 desfase_rgb_nube_max_s=round(max(desfases), 7),
                                 campo_horizontal_deg=CAMPO_HORIZONTAL_DEG, rango_lidar_m=RANGO_M,
                                 min_pixeles_con_rango=min(visibles_caso), max_pixeles_con_rango=max(visibles_caso))
            print(caso_id, todos[caso_id], flush=True)
    if len(fotogramas) == 2:
        montar_comparacion(fotogramas).save(args.salida / "comparacion_rutas.png", optimize=True)
    (args.salida / "detecciones_cajas.json").write_text(
        json.dumps(registros, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (args.salida / "verificacion_video.json").write_text(json.dumps(todos, indent=2) + "\n",
                                                          encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("m20", type=Path)
    parser.add_argument("salida", type=Path)
    parser.add_argument("--caso", choices=CASOS, action="append")
    parser.add_argument("--solo-figuras", action="store_true")
    args = parser.parse_args()
    if args.solo_figuras:
        emitir(args, None)
        return
    provisional = args.salida / "aether_js6300_tres_paneles_m21.temporal.mp4"
    final = args.salida / "aether_js6300_tres_paneles_m21.mp4"
    comando = [
        "ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo",
        "-pixel_format", "rgb24", "-video_size", f"{ANCHO}x{ALTO}", "-framerate", "5",
        "-i", "-", "-vf", "fps=25", "-c:v", "libx264", "-crf", "19", "-preset", "fast",
        "-pix_fmt", "yuv420p", "-threads", "4", "-movflags", "+faststart", str(provisional),
    ]
    with subprocess.Popen(comando, stdin=subprocess.PIPE) as proceso:
        try:
            emitir(args, proceso.stdin)
        except BaseException:
            proceso.kill()
            raise
        finally:
            proceso.stdin.close()
        if proceso.wait():
            raise RuntimeError("FFmpeg no terminó la codificación")
    provisional.replace(final)


if __name__ == "__main__":
    main()
