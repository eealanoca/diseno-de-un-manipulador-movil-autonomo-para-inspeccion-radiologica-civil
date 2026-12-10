"""Genera la lámina y el cuadro de percepción con registros nativos."""

import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m21"))
from nube import ImagenRango, cargar, color_rango
from reproduccion import PAPEL, SECUNDARIO, TINTA, dec, etiqueta, fuente


MODELOS = (("soporte_toma", "Soporte de toma"), ("soporte_entrega", "Soporte de entrega"),
           ("cupon_inspeccion", "Cupón de 2 kg"))


def componer(directorio, salida, tiempos):
    cfg = json.loads((directorio / "parametros.json").read_text(encoding="utf-8"))
    datos = json.loads((directorio / "verificacion_estacion.json").read_text(encoding="utf-8"))
    sellos, nubes = cargar(directorio / "barridos_ros_xyz.bin", cfg["haz_horizontal"], cfg["haz_vertical"])
    reloj = sellos / 1.e9 + cfg["t_origen_s"]
    with (directorio / "rgb/indice.csv").open(encoding="utf-8", newline="") as archivo:
        rgb = list(csv.DictReader(archivo))
    n_rgb = np.array([float(f["t_s"]) + cfg["t_origen_s"] for f in rgb])

    ancho, alto = cfg["camara"]["resolucion_px"]
    proyector = ImagenRango(cfg, ancho, alto)
    lamina = Image.new("RGB", (2 * ancho + 20, 2 * alto + 170), PAPEL)
    dibujo = ImageDraw.Draw(lamina)
    etiqueta(dibujo, (0, 5), "Cámara frontal · RGB", fuente(34, True))
    etiqueta(dibujo, (ancho + 20, 5), "LiDAR 3D · profundidad frontal", fuente(34, True))
    momentos = []
    for i, (t, fase) in enumerate(zip(tiempos, ("Aproximación", "Manipulación"), strict=True)):
        k = int(abs(n_rgb - t).argmin())
        j = int(abs(reloj - n_rgb[k]).argmin())
        if abs(reloj[j] - n_rgb[k]) > .051 or abs(n_rgb[k] - t) > .25:
            raise ValueError("Las imágenes de la lámina requieren sellos simultáneos.")
        momentos.append(float(n_rgb[k]))
        y = 51 + i * (alto + 42)
        with Image.open(directorio / "rgb" / rgb[k]["archivo"]) as imagen:
            lamina.paste(imagen.convert("RGB"), (0, y))
        rango, _ = proyector.proyectar(nubes[j])
        colores = color_rango(np.minimum(rango, 4.) * 2.)
        lamina.paste(Image.fromarray(colores), (ancho + 20, y))
        etiqueta(dibujo, (0, y + alto + 5), f"{fase} · {dec(n_rgb[k], 1)} s de misión", fuente(27), TINTA)

    y = 2 * alto + 109
    etiqueta(dibujo, (ancho + 20, y), "Rango [m]", fuente(26), SECUNDARIO)
    longitud = 320
    x0 = ancho + 154
    for x, color in enumerate(color_rango(np.linspace(0., 8., longitud))):
        dibujo.line((x0 + x, y + 4, x0 + x, y + 19), fill=tuple(color))
    for k in range(5):
        etiqueta(dibujo, (x0 + k * (longitud - 1) / 4, y + 18), str(k) if k < 4 else "≥4", fuente(22), SECUNDARIO, "ma")
    lamina.save(salida / "percepcion_estacion.png", optimize=True)

    lidar, camara = datos["lidar"], datos["rgb"]
    lineas = [
        f"La adquisición conservó {camara['total_muestras']} imágenes RGB y {lidar['total_muestras']} nubes de puntos. "
        r"Las vistas de la figura~\ref{fig:percepcion-estacion-manipulacion} se sincronizaron a "
        f"{dec(momentos[0], 1)} y {dec(momentos[1], 1)}~s.",
        r"\begin{table}[!htbp]",
        r"\centering",
        r"\caption{Retornos LiDAR de la estación antes, durante y después de la transferencia.}",
        r"\label{tab:lidar-estacion-manipulacion}",
        r"\begin{tabular}{@{}lrrrr@{}}\toprule",
        r"Geometría & Primera señal [s] & Llegada & Maniobra & Salida \\",
        r"\midrule",
    ]
    for nombre, rotulo in MODELOS:
        modelo = lidar["modelos"][nombre]
        fases = (modelo[k] for k in ("antes", "maniobra", "despues"))
        evidencia = [f"{fase['muestras_con_evidencia']}/{fase['muestras']}" for fase in fases]
        primer = modelo["antes"]["primera_evidencia_mision_s"]
        if primer is None:
            raise ValueError(f"Falta evidencia de llegada para {nombre}.")
        lineas.append(" & ".join((rotulo, dec(primer, 1), *evidencia)) + r" \\")
    lineas.extend((r"\bottomrule\end{tabular}",
                   r"\notaFuente{Elaboración propia con los mensajes PointCloud2 y las poses de Gazebo. Las fracciones indican nubes con tres o más retornos a menos de 15~mm de una superficie del modelo sobre el total de la fase.}",
                   r"\end{table}"))
    (salida / "resultados_percepcion.tex").write_text("\n".join(lineas) + "\n", encoding="utf-8")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("directorio", type=Path)
    cli.add_argument("salida", type=Path)
    cli.add_argument("--tiempos", type=float, nargs=2, default=(59.4, 72.4))
    args = cli.parse_args()
    args.salida.mkdir(parents=True, exist_ok=True)
    componer(args.directorio, args.salida, args.tiempos)
