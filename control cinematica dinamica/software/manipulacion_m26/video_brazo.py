"""Integra el ensayo 6R y la navegación instrumentada del JS6300."""

import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageOps

from escena_brazo import EscenaBrazo, objeto
from reproduccion import LANCZOS, PAPEL, SECUNDARIO, dec, etiqueta, fuente

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m23"))
from panel_mision import ALTO_MISION, ANCHO_MISION, VISTA_MISION
from video_movil import VistaCruce


RAIZ = Path(__file__).resolve().parents[2]
M25 = RAIZ / "estudios/js6300_m25"
M26 = RAIZ / "estudios/js6300_m26"
ANCHO, ALTO, FPS = ANCHO_MISION, ALTO_MISION, 25
CUADROS_POR_CAPTURA = 5
ACERCAMIENTO = 4.4
FUNDIDO_S = .45
ENTRADA_ZOOM_S, SALIDA_ZOOM_S = 2.1, 2.6  # segundos de la traza del brazo
FASES = ("Aproximación", "Descenso para agarre", "Levantamiento",
         "Traslado", "Descenso para depósito", "Retirada", "Estiba", "Despliegue")
ACCIONES = ("+X", "−X", "+Y", "−Y", "+Z", "−Z")
FUENTE_FASE = fuente(22, True)
FUENTE_ORDEN = fuente(18, True)
FUENTE_Q = fuente(17)
REQUERIDAS = (
    "t_s", "x_base_m", "y_base_m", "z_base_m", "yaw_base_rad",
    "tcp_x_m", "tcp_y_m", "tcp_z_m", "objeto_x_m", "objeto_y_m", "objeto_z_m",
    *(f"q{i}_rad" for i in range(1, 7)),
)


def csv_filas(ruta):
    with ruta.open(encoding="utf-8", newline="") as archivo:
        return list(csv.DictReader(archivo))


def cargar_brazo(carpeta):
    escena = json.loads((carpeta / "escena.json").read_text(encoding="utf-8"))
    maniobras = []
    for dato in csv_filas(carpeta / "traza_brazo.csv"):
        muestra = {clave: float(dato[clave]) for clave in REQUERIDAS}
        for eje in ("roll", "pitch", "yaw"):
            campo = f"objeto_{eje}_rad"
            if dato.get(campo):
                muestra[campo] = float(dato[campo])
        muestra["agarre"] = dato["agarre"].strip().lower() in ("1", "1.0", "true")
        muestra["fase"] = int(float(dato["fase"]))
        maniobras.append(muestra)
    tiempos = np.array([m["t_s"] for m in maniobras])
    estados = np.array([[m[k] for k in REQUERIDAS] for m in maniobras])
    if len(tiempos) < 3 or not np.isfinite(estados).all() or np.any(np.diff(tiempos) <= 0.):
        raise ValueError("La traza del brazo requiere estados finitos y sellos crecientes.")
    if abs(tiempos[0]) > .05:
        raise ValueError("La traza del brazo debe empezar en el origen de su reloj local.")
    archivo = carpeta / "decisiones_brazo.jsonl"
    decisiones = [json.loads(l) for l in archivo.read_text(encoding="utf-8").splitlines() if l.strip()]
    if not decisiones:
        raise ValueError("La traza del brazo requiere al menos una decisión DQN registrada.")
    sellos = np.array([float(d["t_s"]) for d in decisiones])
    if not np.isfinite(sellos).all() or np.any(np.diff(sellos) < 0.) or sellos[0] < tiempos[0] - 1.e-7:
        raise ValueError("El registro DQN requiere sellos crecientes en el reloj de la maniobra.")
    for evento in decisiones:
        if "q_valor" in evento:
            aptas = np.asarray(evento["admisibles"], dtype=bool)
            valores = np.asarray(evento["q_valor"], dtype=float)
            elegida = int(evento["accion"])
            if not aptas[elegida] or not np.isclose(valores[elegida], valores[aptas].max()):
                raise ValueError(f"La orden DQN no corresponde al máximo admisible a {evento['t_s']} s.")
    return escena, maniobras, tiempos, decisiones


def extraer_cuadros(video, primer, ultimo):
    inicio = primer * CUADROS_POR_CAPTURA
    fin = (ultimo + 1) * CUADROS_POR_CAPTURA
    filtros = f"trim=start_frame={inicio}:end_frame={fin},select='not(mod(n,{CUADROS_POR_CAPTURA}))'"
    comando = ["ffmpeg", "-v", "error", "-threads", "2", "-i", str(video), "-vf", filtros,
               "-vsync", "0", "-pix_fmt", "rgb24", "-an", "-f", "rawvideo", "pipe:1"]
    retorno = subprocess.run(comando, check=True, stdout=subprocess.PIPE)
    bloque = ANCHO * ALTO * 3
    if len(retorno.stdout) != bloque * (ultimo - primer + 1):
        raise ValueError("El video base y su tabla de sincronización no tienen la misma secuencia.")
    return [Image.frombytes("RGB", (ANCHO, ALTO), retorno.stdout[i:i+bloque])
            for i in range(0, len(retorno.stdout), bloque)]


def primer_retorno(filas):
    for i, fila in enumerate(filas):
        if i > 0 and fila.get("decision") == "retorno" and filas[i-1].get("decision") == "inspeccion":
            return i
    raise ValueError("Falta la transición de inspección a regreso en la navegación de referencia.")


class Navegacion:
    def __init__(self, media, video, caso, percepcion=None):
        self.video = video
        filas = csv_filas(media / "sincronizacion_video.csv")
        self.nativa = caso is not None
        carpeta = caso if self.nativa else media / "cruce_cercano"
        configuracion = json.loads((carpeta / "parametros.json").read_text(encoding="utf-8"))
        self.vista = VistaCruce(carpeta, configuracion, mision=True, percepcion=percepcion)
        control = csv_filas(carpeta / "registro_ros_m17.csv")
        if self.nativa:
            permanencia = [fila for fila in control if fila.get("modo") == "manipulacion"]
            if not permanencia:
                raise ValueError("El lazo nuevo carece de fase de manipulación.")
            self.inicio = float(permanencia[0]["t_s"])
            self.fin = float(permanencia[-1]["t_s"])
            indices = [i for i, fila in enumerate(filas) if self.inicio - 1.e-7 <= float(fila["t_control_s"])
                       <= self.fin + 1.e-7]
            if not indices:
                raise ValueError("Faltan sensores nativos en la fase de manipulación registrada.")
            primero, ultimo = indices[0], indices[-1]
        else:
            primero = ultimo = primer_retorno(filas)
            self.inicio = float(filas[primero]["t_rgb_s"])
            self.fin = None
        self.primero, self.ultimo = primero, ultimo
        self.cuadros = extraer_cuadros(video, primero, ultimo)
        self.filas = filas[primero:ultimo+1]
        self.t_sensor = np.array([float(f["t_control_s"]) for f in self.filas])
        t_control = np.array([float(f["t_s"]) for f in control])
        self.indices_control = np.searchsorted(t_control, self.t_sensor - 1.e-8)
        if np.any(self.indices_control >= len(control)) or not np.allclose(
                t_control[self.indices_control], self.t_sensor, atol=1.e-7, rtol=0.):
            raise ValueError("Los cuadros de navegación requieren la pose del mismo ciclo ROS 2.")
        self.control = control
        self.recorrido = np.array([[float(f[eje]) for eje in ("x_m", "y_m")] for f in control])

    def mostrar(self, tiempo):
        instante = self.inicio + tiempo
        i = max(0, int(np.searchsorted(self.t_sensor, instante + 1.e-8, side="right")) - 1)
        indice = self.indices_control[i]
        return self.cuadros[i], self.control[indice], self.recorrido[:indice + 1]


def suavizar(fraccion):
    u = float(np.clip(fraccion, 0., 1.))
    return u * u * (3. - 2. * u)


def progreso_zoom(tiempo, duracion):
    entrada = (tiempo - FUNDIDO_S) / ENTRADA_ZOOM_S
    salida = (duracion - tiempo - FUNDIDO_S) / SALIDA_ZOOM_S
    return suavizar(min(entrada, salida))


def centro_maniobra(filas):
    puntos = np.array([[fila[f"tcp_{eje}_m"] for eje in "xyz"] for fila in filas])
    puntos = np.vstack((puntos, [objeto(fila) for fila in filas]))
    return (puntos.min(axis=0) + puntos.max(axis=0)) / 2.


def pintar_decision(imagen, fila, evento, masa, opacidad):
    x0, y0, ancho, alto = VISTA_MISION
    origen = (x0, y0 + alto + 10)
    area = (origen[0], origen[1], origen[0] + ancho, origen[1] + 61)
    franja = Image.new("RGB", (ancho, 61), PAPEL)
    dibujo = ImageDraw.Draw(franja)
    etapa = FASES[fila["fase"]]
    etiqueta(dibujo, (4, 0), f"{etapa}  ·  {dec(masa, 0)} kg", FUENTE_FASE)
    if evento is not None:
        elegida = evento.get("accion")
        if isinstance(elegida, str) and elegida.lstrip("-").isdigit():
            elegida = int(elegida)
        orden = ACCIONES[elegida] if isinstance(elegida, int) and 0 <= elegida < 6 else (elegida or "Compuerta")
        etiqueta(dibujo, (ancho - 4, 2), f"Última orden  {orden}", FUENTE_ORDEN, "#8a4a1e", "ra")
        valores = evento.get("q_valor", evento.get("valores_q", evento.get("q")))
        if np.shape(valores) == (6,):
            if not np.isfinite(valores).all():
                raise ValueError("Los valores Q visualizados deben ser finitos.")
            etiqueta(dibujo, (ancho / 2 + 31, 2), "Valores Q  ·  × Veto", FUENTE_Q, SECUNDARIO, "ma")
            mascara = evento.get("admisibles", [True] * 6)
            for indice, (valor, admisible) in enumerate(zip(valores, mascara, strict=True)):
                x = 3 + 110 * indice
                tono = SECUNDARIO if admisible else "#6e767e"
                if indice == elegida:
                    tono = "#8a4a1e"
                    dibujo.rounded_rectangle((x, 32, x + 106, 59), 4, fill="#f1ded0")
                veto = " ×" if not admisible else ""
                etiqueta(dibujo, (x + 4, 37), f"{ACCIONES[indice]} {dec(valor, 1)}{veto}", FUENTE_Q, tono)
    fondo = imagen.crop(area)
    imagen.paste(Image.blend(fondo, franja, opacidad), origen)


def pantalla(fila, evento, escena, nav, duracion, masa, enfoque, tiempo):
    referencia, pose_nav, recorrido = nav.mostrar(tiempo)
    opacidad = suavizar(min(tiempo, duracion - tiempo) / FUNDIDO_S)
    if opacidad == 0.:
        return referencia
    progreso = progreso_zoom(tiempo, duracion)
    ampliacion = 1. + (ACERCAMIENTO - 1.) * progreso
    x, y, ancho, alto = VISTA_MISION
    geometria = None
    if not nav.vista.brazo_nativo:
        geometria = escena.geometria(fila, escena.poses(fila), incluir_estacion=not nav.vista.cupon)
    escena_exterior = nav.vista.render(pose_nav, recorrido, None, [], {}, ancho, alto,
                                       geometria_articulada=geometria, enfoque=enfoque,
                                       progreso_zoom=progreso, ampliacion=ampliacion, t_escena_s=nav.inicio + tiempo)
    cuadro = referencia.copy()
    # Se mezclan las mallas a encuadre constante antes y después del zoom.
    fondo = referencia.crop((x, y, x + ancho, y + alto))
    cuadro.paste(Image.blend(fondo, escena_exterior, opacidad), (x, y))
    pintar_decision(cuadro, fila, evento, masa, opacidad)
    return cuadro


def generar_lamina(salida, escena, filas, tiempos):
    altos = np.array([m["objeto_z_m"] for m in filas])
    z0 = altos[0]
    fin = objeto(filas[-1])
    candidatas_deposito = [i for i, m in enumerate(filas) if m["fase"] in (5, 6) and not m["agarre"]]
    levantamiento = [i for i, m in enumerate(filas) if m["fase"] == 2 and m["agarre"]]
    traslado = [i for i, m in enumerate(filas) if m["fase"] == 3 and m["agarre"]]
    a = max(levantamiento, key=lambda i: altos[i]) if levantamiento else int(np.argmax(altos))
    if candidatas_deposito:
        salida_garra_s = tiempos[candidatas_deposito[0]] + .65
        c = min(int(np.searchsorted(tiempos, salida_garra_s)), len(filas) - 1)
    else:
        c = len(filas) - 1
    b = traslado[len(traslado)//2] if traslado else (a+c)//2
    cierre = "C. Depósito" if candidatas_deposito else "C. Estado final"
    ventanas = ((a, "A. Levantamiento"), (b, "B. Traslado"), (c, cierre))
    academica = Image.new("RGB", (1700, 476), PAPEL)
    dibujo = ImageDraw.Draw(academica)
    for k, (i, titulo) in enumerate(ventanas):
        x = 7 + 565 * k
        etiqueta(dibujo, (x, 8), titulo, fuente(33, True))
        recorte = escena.dibujar(filas[i], filas[:i+1:4]).crop((252, 108, 932, 600))
        vista = ImageOps.fit(recorte, (547, 321), LANCZOS)
        academica.paste(vista, (x, 51))
        delta_z = 1000. * (altos[i] - z0)
        error = 1000. * np.linalg.norm((objeto(filas[i]) - fin)[:2])
        etiqueta(dibujo, (x, 390), f"t = {dec(tiempos[i], 2)} s  ·  Δz = {dec(delta_z, 1)} mm", fuente(28))
        etiqueta(dibujo, (x, 431), f"Distancia al centro final en planta  {dec(error, 1)} mm", fuente(25), SECUNDARIO)
    lamina = salida / ".maniobra_m26.tmp.png"
    academica.save(lamina, optimize=True)
    lamina.replace(salida / "maniobra_m26.png")
    return a


def fotogramas_brazo(salida, escena, filas, tiempos, decisiones, nav, duracion, masa, factor, muestra_lamina):
    inicio_render = np.arange(0., duracion / factor, 1. / FPS) * factor
    momentos = np.append(inicio_render, duracion)
    reloj = np.array([float(d["t_s"]) for d in decisiones])
    enfoque = centro_maniobra(filas)
    comando = ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pixel_format", "rgb24",
               "-video_size", f"{ANCHO}x{ALTO}", "-framerate", str(FPS), "-i", "pipe:0",
               "-threads", "3", "-c:v", "libx264", "-preset", "fast", "-crf", "18",
               "-pix_fmt", "yuv420p", str(salida / "inserto_brazo_m26.mp4")]
    elegido = False
    with subprocess.Popen(comando, stdin=subprocess.PIPE) as video:
        for t in momentos:
            i = max(0, min(len(filas)-1, int(np.searchsorted(tiempos, t, side="right")) - 1))
            j = int(np.searchsorted(reloj, t, side="right")) - 1
            actual = filas[i]
            evento = decisiones[j] if j >= 0 else None
            cuadro = pantalla(actual, evento, escena, nav, duracion, masa, enfoque, t)
            if not elegido and i >= muestra_lamina:
                cuadro.save(salida / "fotograma_brazo_m26.png", optimize=True)
                elegido = True
            video.stdin.write(cuadro.tobytes())
        video.stdin.close()
        if video.wait():
            raise ValueError("FFmpeg rechazó el inserto de manipulación.")
    return len(momentos)


def montar(nav, salida):
    entrada = salida / "inserto_brazo_m26.mp4"
    destino = salida / "aether_js6300_mision_m26.mp4"
    posterior = (nav.ultimo+1) * CUADROS_POR_CAPTURA if nav.nativa else nav.primero * CUADROS_POR_CAPTURA
    anterior = nav.primero * CUADROS_POR_CAPTURA
    filtros = (f"[0:v]trim=end_frame={anterior},setpts=PTS-STARTPTS[ida];"
               f"[0:v]trim=start_frame={posterior},setpts=PTS-STARTPTS[vuelta];"
               "[1:v]setpts=PTS-STARTPTS[brazo];[ida][brazo][vuelta]concat=n=3:v=1:a=0[v]")
    comando = ["ffmpeg", "-v", "error", "-y", "-i", str(nav.video), "-i", str(entrada),
               "-filter_complex", filtros, "-map", "[v]", "-threads", "4", "-c:v", "libx264",
               "-preset", "fast", "-crf", "18", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
               str(destino)]
    subprocess.run(comando, check=True)
    subprocess.run(["ffmpeg", "-v", "error", "-xerror", "-i", str(destino),
                    "-f", "null", "-"], check=True)
    entrada.unlink()
    return anterior / FPS, posterior / FPS


def error_reconstruccion(escena, filas):
    maximo = 0.
    for i in np.linspace(0, len(filas) - 1, min(len(filas), 100)).astype(int):
        fila = filas[i]
        declarado = np.array([fila[f"tcp_{eje}_m"] for eje in ("x", "y", "z")])
        calculado = escena.poses(fila)["tool0"][:3, 3]
        maximo = max(maximo, float(np.linalg.norm(calculado - declarado)))
    if maximo > .005:
        raise ValueError(f"URDF y traza del TCP difieren hasta {1000. * maximo:.2f} mm.")
    return maximo


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--salida", type=Path, default=M26)
    cli.add_argument("--brazo", type=Path, default=M26 / "brazo")
    cli.add_argument("--media-navegacion", type=Path, default=M25)
    cli.add_argument("--video-navegacion", type=Path, default=M25 / "aether_js6300_mision_m25.mp4")
    cli.add_argument("--caso-nativo", type=Path)
    cli.add_argument("--percepcion-nativa", type=Path, help="Adquisición RGB/LiDAR con la estación presente.")
    cli.add_argument("--solo-lamina", action="store_true")
    cli.add_argument("--urdf", type=Path, default=M25 / "cruce_cercano/aether_js6300_m23.urdf")
    cli.add_argument("--factor", type=float, default=1.30, help="Segundos de maniobra por segundo de reproducción.")
    args = cli.parse_args()
    if not np.isfinite(args.factor) or args.factor <= 0.:
        cli.error("El factor de reproducción debe ser positivo.")
    args.salida.mkdir(parents=True, exist_ok=True)
    descripcion, filas, tiempos, decisiones = cargar_brazo(args.brazo)
    escena = EscenaBrazo(args.urdf, descripcion, filas[0], filas[-1])
    error_tcp = error_reconstruccion(escena, filas)
    muestra_lamina = generar_lamina(args.salida, escena, filas, tiempos)
    if args.solo_lamina:
        return
    masa = float(descripcion.get("carga_movida_kg", descripcion.get("objeto_masa_kg", 2.)))
    nav = Navegacion(args.media_navegacion, args.video_navegacion, args.caso_nativo, args.percepcion_nativa)
    if nav.nativa and abs(nav.fin - nav.inicio - tiempos[-1]) > 1.:
        cli.error("La pausa nativa difiere en más de 1 s de la duración medida del brazo.")
    duracion = float(tiempos[-1])
    cuadros = fotogramas_brazo(args.salida, escena, filas, tiempos, decisiones, nav,
                               duracion, masa, args.factor, muestra_lamina)
    antes, despues = montar(nav, args.salida)
    datos = {
        "navegacion_nativa_m26": nav.nativa, "inicio_mision_s": nav.inicio,
        "estacion_en_gazebo": nav.vista.cupon, "brazo_en_gazebo": nav.vista.brazo_nativo,
        "inicio_inserto_video_s": antes, "reanuda_video_fuente_s": despues,
        "duracion_brazo_simulada_s": duracion, "factor_maniobra": args.factor,
        "primer_sensor_camara_s": float(nav.filas[0]["t_rgb_s"]),
        "ultimo_sensor_camara_s": float(nav.filas[-1]["t_rgb_s"]),
        "elevacion_maxima_m": max(f["objeto_z_m"] for f in filas) - filas[0]["objeto_z_m"],
        "error_maximo_tcp_urdf_m": error_tcp,
        "decisiones_registradas": len(decisiones), "fotogramas_sensores": len(nav.cuadros),
        "fin_inserto_video_s": antes + cuadros / FPS,
        "zoom_exterior": {"ampliacion_maxima": ACERCAMIENTO, "entrada_s_maniobra": ENTRADA_ZOOM_S,
                          "salida_s_maniobra": SALIDA_ZOOM_S, "fundido_s_maniobra": FUNDIDO_S,
                          "vista_xy_ancho_alto_px": VISTA_MISION},
    }
    (args.salida / "verificacion_video_m26.json").write_text(
        json.dumps(datos, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(datos, ensure_ascii=False))


if __name__ == "__main__":
    main()
