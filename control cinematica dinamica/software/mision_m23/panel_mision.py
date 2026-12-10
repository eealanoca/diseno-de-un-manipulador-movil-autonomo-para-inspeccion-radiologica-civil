"""Mapa de tasas y lectura dosimétrica para el recorrido completo de AETHER."""

from matplotlib import colormaps
import numpy as np
from PIL import Image, ImageDraw, ImageOps

from campo_decision import color_paso
from decision_3d import actualizar_pose, campo_m12, caras_elemento, sin_pose
from reproduccion import FONDO, LANCZOS, NOTA, PAPEL, SECUNDARIO, SECCION, TINTA, TITULO, borde, dec, etiqueta, fuente


ANCHO_MISION, ALTO_MISION = 1920, 1080
VISTA_MISION = (602, 146, 664, 573)  # x, y, ancho, alto
PALETA = colormaps["cividis"]
GRAFICA = "#206d82"
RESERVA = "#eebf57"
LIMITE = "#a65041"
SIN_COBERTURA = (221, 229, 235)
MURO = "#566e7d"
TEXTO_LECTURA = fuente(50, True)
TEXTO_SECUNDARIO = fuente(23)
TEXTO_MEDIO = fuente(29, True)


def dato(fila, campo):
    entrada = fila.get(campo, "")
    return float(entrada) if entrada and np.isfinite(float(entrada)) else None


def color_campo(log_tasa):
    u = np.clip(np.nan_to_num(np.asarray(log_tasa)) / 4., 0., 1.)
    return PALETA(u, bytes=True)[..., :3]


def resaltar_suelo(caras, colores, campo):
    centros = caras.mean(axis=1)
    centros[:, 2] = .80
    log_tasa = campo(centros)
    brillo = np.where(np.isfinite(log_tasa), np.clip((log_tasa - .55) / 2.75, .20, .96), 0.)
    return np.uint8(colores * (1. - brillo[:, None]) + color_campo(log_tasa) * brillo[:, None])


def glosa(indicacion, etiqueta_sin_valor="—"):
    return etiqueta_sin_valor if indicacion is None else dec(indicacion, 3 if indicacion < 10. else 2)


def rotulo_retorno(d, decision):
    candidatas = decision["candidatos"]
    elegida = next((c for c in candidatas if c["seleccionada"]), None)
    v, w = decision.get("aplicada", (0., 0.))
    if decision.get("paro_contingencia"):
        maniobra = "Parada de contingencia"
    elif abs(v) < 1.e-8:
        maniobra = "Giro en el sitio" if abs(w) >= 1.e-8 else "Espera"
    elif v < 0.:
        maniobra = "Acople en reversa"
    elif decision["regimen_retorno"] == "acople":
        maniobra = "Ajuste de acople"
    elif decision.get("caja") is not None and not np.allclose(
            (v, w), decision["referencia_retorno"], atol=1.e-7, rtol=0.):
        maniobra = "Ajuste ante la caja"
    else:
        maniobra = "Marcha hacia la base"
    peso = f" · Elegida {dec(100. * elegida['peso'], 1)} %" if elegida else ""
    opciones = f"Viables {sum(c['admisible'] for c in candidatas)}/{len(candidatas)}{peso}"
    d.rounded_rectangle((615, 158, 965, 243), 5, fill="#152c3d", outline="#6e8392")
    etiqueta(d, (627, 164), maniobra, TEXTO_SECUNDARIO, PAPEL)
    etiqueta(d, (627, 196), opciones, NOTA, "#e5ecf2")
    etiqueta(d, (627, 218), f"v {dec(v, 3)} m/s   ω {dec(w, 3)} rad/s", NOTA, "#e5ecf2")


class MapaRadiacion:
    """Proyección en planta de la malla OpenMC. La ruta registrada se dibuja por separado."""

    origen = np.array([-.28, -.12])
    maximo = np.array([11.92, 11.04])

    def __init__(self, archivo_campo, puntos, mundo, origen_sdf):
        self.pasos = np.asarray(puntos, dtype=float)[:, :2]
        self.ancho, self.alto = 480, 440
        self.escala = np.array([self.ancho, self.alto]) / (self.maximo - self.origen)
        x = self.origen[0] + (np.arange(self.ancho) + .5) / self.escala[0]
        y = self.maximo[1] - (np.arange(self.alto) + .5) / self.escala[1]
        xx, yy = np.meshgrid(x, y)
        campo = campo_m12(archivo_campo)
        bruto = campo((xx, yy, np.full_like(xx, .80)))
        color = color_campo(bruto).copy()
        color[~np.isfinite(bruto)] = SIN_COBERTURA
        self.imagen = Image.fromarray(color, mode="RGB")
        self.dibujar_muros(mundo, origen_sdf)
        self.proyeccion_pasos = self.proyectar(self.pasos)

    def dibujar_muros(self, mundo, origen_sdf):
        d = ImageDraw.Draw(self.imagen)
        for modelo in mundo.findall("model"):
            if not modelo.get("name", "").startswith("muro_"):
                continue
            for visual in modelo.findall("link/visual"):
                caras = caras_elemento(visual, origen_sdf, limite=350)
                if not len(caras):
                    continue
                caras = [actualizar_pose(actualizar_pose(c, sin_pose(visual)), sin_pose(modelo)) for c in caras]
                z = min(c[:, 2].min() for c in caras)
                if z > .80:
                    continue
                for cara in caras:
                    if np.allclose(cara[:, 2], z, atol=1.e-4):
                        d.polygon(list(map(tuple, self.proyectar(cara[:, :2]))), fill=MURO)

    def proyectar(self, puntos):
        p = np.asarray(puntos)
        return (p - (self.origen[0], self.maximo[1])) * self.escala * (1., -1.)

    def dibujar(self, lienzo, x, y, fila, historia):
        planta = self.imagen.copy()
        d = ImageDraw.Draw(planta)
        blando, oscuro = "#e6f1f5", "#101f32"
        ruta = [tuple(q) for q in self.proyectar(historia)[::2]]
        centro = self.proyectar([float(fila["x_m"]), float(fila["y_m"])])
        ruta.append(tuple(centro))
        if len(ruta) > 1:
            d.line(ruta, width=7, fill=oscuro, joint="curve")
            d.line(ruta, width=4, fill="#f6f7f5", joint="curve")
        for i in (0, len(self.pasos) - 1):
            u, v = self.proyeccion_pasos[i]
            r = 6
            d.ellipse((u - r, v - r, u + r, v + r), fill=blando, outline=oscuro, width=2)
        u, v = centro
        rumbo = float(fila["yaw_rad"])
        eje = np.array([np.cos(rumbo), -np.sin(rumbo)])
        lateral = np.array([-eje[1], eje[0]])
        d.ellipse((u - 8, v - 8, u + 8, v + 8), fill="#f78b42", outline=oscuro, width=2)
        punta = np.array([centro + 15 * eje, centro - 3 * eje + 5 * lateral, centro - 3 * eje - 5 * lateral])
        d.polygon([tuple(p) for p in punta], fill="#f78b42", outline=oscuro)
        lienzo.paste(planta, (x, y))
        d = ImageDraw.Draw(lienzo)
        d.rectangle((x, y, x + self.ancho, y + self.alto), outline="#b1bec7")
        for xx in (0, 2, 4, 6, 8, 10):
            px = x + self.proyectar([xx, 0])[0]
            d.line((px, y + self.alto, px, y + self.alto + 6), fill=SECUNDARIO)
            etiqueta(d, (px, y + self.alto + 8), str(xx), NOTA, SECUNDARIO, "mt")
        for yy in (0, 2, 4, 6, 8, 10):
            py = y + self.proyectar([0, yy])[1]
            d.line((x - 5, py, x, py), fill=SECUNDARIO)
            etiqueta(d, (x - 9, py), str(yy), NOTA, SECUNDARIO, "rm")
        for i, texto in ((0, "Base"), (len(self.pasos) - 1, "Objetivo")):
            px, py = self.proyeccion_pasos[i] + np.array([x, y - 14])
            px = np.clip(px, x + 28, x + self.ancho - 44)
            d.rounded_rectangle((px - 36, py - 18, px + 36, py + 4), 4, fill=oscuro)
            etiqueta(d, (px, py - 7), texto, NOTA, PAPEL, "mm")

    @staticmethod
    def leyenda(d, x, y, ancho):
        etiqueta(d, (x, y), "Tasa de dosis [Gy(Si)/h] · escala logarítmica", TEXTO_SECUNDARIO)
        colores = color_campo(np.linspace(0., 4., ancho))
        for j, color in enumerate(colores):
            d.line((x + j, y + 32, x + j, y + 49), fill=tuple(color))
        for i, texto in enumerate(("≤1", "10", "100", "1000", "≥10 000")):
            posicion = x + i * (ancho - 1) / 4
            ancla = "lt" if i == 0 else "rt" if i == 4 else "mt"
            etiqueta(d, (posicion, y + 52), texto, NOTA, SECUNDARIO, ancla)


class PanelMision:
    def __init__(self, config, archivo_campo, filas, mundo, origen_sdf):
        self.mapa = MapaRadiacion(archivo_campo, config["puntos"], mundo, origen_sdf)
        self.instrumento = config["instrumento"]
        self.presupuestos = config["dosis"]["presupuesto_Gy"]
        self.tiempos = np.array([float(f["t_s"]) for f in filas])
        self.acumuladas = np.array([dato(f, "cota_camara_Gy") for f in filas], dtype=float)
        self.duracion = float(self.tiempos[-1])

    def curva_acumulada(self, d, x, y, ancho, alto, tiempo):
        limite = self.presupuestos.get("camara", self.presupuestos["general"])
        nivel = lambda v: y + alto - np.clip(v / limite, 0., 1.) * alto

        d.rectangle((x, y, x + ancho, y + alto), fill="#f4f7fa", outline="#c1cfd8")
        d.line((x, y, x + ancho, y), fill=LIMITE, width=2)
        d.line((x, y + alto / 2., x + ancho, y + alto / 2.), fill="#d7e1e7", width=1)
        for t in (0., tiempo, self.duracion):
            pos = x + t / self.duracion * ancho
            d.line((pos, y, pos, y + alto), fill="#b4c4cf", width=1)
        bool_hist = (self.tiempos <= tiempo + 1.e-7) & np.isfinite(self.acumuladas)
        xy = np.column_stack((x + self.tiempos[bool_hist] / self.duracion * ancho, nivel(self.acumuladas[bool_hist])))
        if len(xy) >= 2:
            d.polygon([*map(tuple, xy), (xy[-1, 0], y + alto), (xy[0, 0], y + alto)], fill="#b1e2e5")
            d.line(list(map(tuple, xy)), fill=GRAFICA, width=3)
        if len(xy):
            a, b = xy[-1]
            d.ellipse((a - 4, b - 4, a + 4, b + 4), fill=GRAFICA)
        etiqueta(d, (x - 9, y), dec(limite, 1), NOTA, SECUNDARIO, "rm")
        etiqueta(d, (x - 9, y + alto), "0", NOTA, SECUNDARIO, "rm")
        etiqueta(d, (x, y + alto + 4), "0 s", NOTA, SECUNDARIO)
        etiqueta(d, (x + ancho, y + alto + 4), f"{dec(self.duracion, 0)} s", NOTA, SECUNDARIO, "rt")

    def dose(self, d, fila, accion):
        def recuadro(x, fin):
            borde(d, (x, 811, fin, 1058))

        recuadro(24, 575)
        recuadro(589, 1279)
        recuadro(1293, 1896)

        etiqueta(d, (43, 826), "Dosímetro gamma virtual · Mirion STHF-R", SECCION)
        indicacion = dato(fila, "indicacion_Sv_h")
        medida = glosa(indicacion, "Sin lectura")
        etiqueta(d, (43, 862), f"{medida} Sv/h" if indicacion is not None else medida, TEXTO_LECTURA)
        tope = f"{self.instrumento['maximo']:,.0f}".replace(",", ".")
        etiqueta(d, (43, 927), f"Tope de medición  {tope} Sv/h", TEXTO_MEDIO, SECUNDARIO)
        integrada = dato(fila, "indicacion_acumulada_parcial_Sv")
        etiqueta(d, (43, 971), f"Indicación integrada   {glosa(integrada)} Sv", TEXTO_SECUNDARIO, TINTA)
        edad = dato(fila, "edad_lectura_s")
        estado = fila.get("estado_lectura", "")
        etiqueta(d, (43, 1014), f"Estado  {estado}  ·  edad {dec(edad, 2)} s", NOTA, SECUNDARIO)

        etiqueta(d, (609, 826), "Dosis acumulada de cámara · cota de diseño", SECCION)
        dosis = dato(fila, "cota_camara_Gy")
        limite = self.presupuestos.get("camara", self.presupuestos["general"])
        valor = f"{glosa(dosis)} / {dec(limite, 2)} Gy(Si)"
        etiqueta(d, (609, 859), valor, TEXTO_LECTURA, TINTA)
        tasa = 100 * dosis / limite if dosis is not None else None
        etiqueta(d, (1257, 879), f"{dec(tasa, 1)} % del presupuesto", TEXTO_SECUNDARIO, SECUNDARIO, "rt")
        self.curva_acumulada(d, 660, 939, 583, 82, float(fila["t_s"]))

        etiqueta(d, (1313, 826), "Reserva de regreso · canal cámara", SECCION)
        reserva = dato(fila, "retorno_camara_Gy")
        margen = None if reserva is None or dosis is None else limite - dosis - reserva
        etiqueta(d, (1313, 857), f"{glosa(reserva)} Gy(Si)", TEXTO_MEDIO, TINTA)
        etiqueta(d, (1313, 895), f"Margen tras reservar la vuelta  {glosa(margen)} Gy(Si)", TEXTO_SECUNDARIO,
                 LIMITE if margen is not None and margen < 0 else TINTA)
        x, y, ancho = 1313, 935, 550
        d.rounded_rectangle((x, y, x + ancho, y + 14), 3, fill="#e2e9ef")
        tramos = [np.clip((dosis or 0.) / limite, 0., 1.), np.clip(((dosis or 0.) + (reserva or 0.)) / limite, 0., 1.)]
        d.rectangle((x, y, x + ancho * tramos[0], y + 14), fill=GRAFICA)
        d.rectangle((x + ancho * tramos[0], y, x + ancho * tramos[1], y + 14), fill=RESERVA)
        for pos, texto, color in ((x, "Acumulada", GRAFICA), (x + 150, "Reserva", RESERVA)):
            d.rectangle((pos, y + 27, pos + 17, y + 39), fill=color)
            etiqueta(d, (pos + 27, y + 23), texto, NOTA, SECUNDARIO)
        etiqueta(d, (1863, y + 23), f"Límite {dec(limite, 2)} Gy(Si)", NOTA, SECUNDARIO, "rt")
        etiqueta(d, (1313, 994), accion, TEXTO_MEDIO, TINTA)
        rechazo = fila.get("motivo", "").startswith("reserva_insuficiente")
        clave = "utilizacion_proximo_tramo_046" if rechazo else "utilizacion_prevista"
        fraccion = dato(fila, clave)
        if fraccion is not None:
            texto = "Tramo rechazado" if rechazo and fraccion > 1. else "Previsión máxima"
            color = LIMITE if fraccion > 1. else SECUNDARIO
            etiqueta(d, (1313, 1031), f"{texto}  {dec(100 * fraccion, 1)} %", NOTA, color)

    def componer(self, anterior, titulo, fila, decision, historia, vista, ruta, cajas, accion):
        imagen = Image.new("RGB", (ANCHO_MISION, ALTO_MISION), FONDO)
        d = ImageDraw.Draw(imagen)
        etiqueta(d, (24, 17), "AETHER  /  Misión en el búnker JS6300", TITULO)
        etiqueta(d, (26, 61), f"{titulo}  ·  Carga de 2 kg", TEXTO_SECUNDARIO, SECUNDARIO)
        etiqueta(d, (1893, 21), f"Tiempo de misión  {dec(float(fila['t_s']), 1)} s", TEXTO_MEDIO, TINTA, "ra")
        proceso = "Gazebo Harmonic  ·  ROS 2"
        if fila.get("simulink_m20") == "1":
            proceso += "  ·  Simulink"
        etiqueta(d, (1893, 61), proceso, TEXTO_SECUNDARIO, SECUNDARIO, "ra")

        borde(d, (24, 96, 575, 796))
        etiqueta(d, (43, 110), "Campo de radiación OpenMC", SECCION)
        etiqueta(d, (43, 144), "Planta a 0,80 m sobre el piso · coordenadas en m", TEXTO_SECUNDARIO, SECUNDARIO)
        self.mapa.dibujar(imagen, 60, 179, fila, historia)
        self.mapa.leyenda(d, 60, 661, 480)
        d.line((63, 753, 87, 753), fill=TINTA, width=6)
        d.line((63, 753, 87, 753), fill=PAPEL, width=3)
        etiqueta(d, (95, 753), "Recorrido medido", NOTA, SECUNDARIO, "lm")
        d.ellipse((299, 746, 313, 760), fill="#f78b42", outline=TINTA, width=2)
        etiqueta(d, (324, 753), "AETHER", NOTA, SECUNDARIO, "lm")
        d.rectangle((405, 746, 419, 760), fill=SIN_COBERTURA, outline="#a4b1bc")
        etiqueta(d, (426, 753), "Sin cobertura", NOTA, SECUNDARIO, "lm")

        borde(d, (589, 96, 1279, 796))
        etiqueta(d, (604, 110), "Decisiones sobre el piso", SECCION)
        x, y, ancho, alto = VISTA_MISION
        escena = vista.render(fila, historia, ruta, cajas, decision, ancho, alto)
        imagen.paste(escena, (x, y))
        retorno = decision.get("regimen_retorno")
        if retorno:
            rotulo_retorno(d, decision)
        elif decision.get("modo") == "espera":
            d.rounded_rectangle((615, 158, 818, 190), 4, fill="#152c3d")
            etiqueta(d, (626, 163), "Parada ante el cruce", TEXTO_SECUNDARIO, PAPEL)
        etiqueta(d, (604, 738), "Preferencia de paso [%]", NOTA, SECUNDARIO)
        for i, color in enumerate(color_paso(np.linspace(0., 1., 198))):
            d.line((797 + i, 742, 797 + i, 753), fill=tuple(color))
        for ix, texto in ((797, "0"), (896, "50"), (994, "100")):
            etiqueta(d, (ix, 755), texto, NOTA, SECUNDARIO, "mt")
        d.line((1040, 748, 1066, 748), fill="#ec7737", width=4)
        etiqueta(d, (1074, 748), "Maniobra elegida", NOTA, SECUNDARIO, "lm")
        if retorno:
            etiqueta(d, (604, 769), "Campo local en el borde de la huella según el sentido de marcha",
                     NOTA, SECUNDARIO)

        # Se reutilizan las imágenes nativas compuestas por el flujo M23.
        for original, nueva in (((1115, 97, 1705, 461), (1293, 96, 1897, 439)),
                                ((1115, 471, 1705, 856), (1293, 451, 1897, 797))):
            x0, y0, x1, y1 = nueva
            foto = ImageOps.contain(anterior.crop(original), (x1 - x0, y1 - y0), LANCZOS)
            imagen.paste(foto, (x0 + (x1 - x0 - foto.width) // 2, y0 + (y1 - y0 - foto.height) // 2))

        self.dose(d, fila, accion)
        return imagen
