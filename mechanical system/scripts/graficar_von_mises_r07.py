"""Traza las lecturas de von Mises de AETHER en los CSV de SimSolid."""

import argparse
import csv
import itertools
from pathlib import Path
import struct
from zipfile import ZipFile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.colors import Normalize
from matplotlib.patches import Rectangle
import numpy as np


RAIZ = Path(__file__).resolve().parents[2]
ESTUDIO = RAIZ / "mechanical system/simsolid/estudios_avanzados"
CASOS = (
    ("Gravedad", "gravedad"),
    ("Longitudinal +X", "longitudinal"),
    ("Longitudinal −X", "Nuevos_casos/X_menos"),
    ("Lateral +Y", "lateral"),
    ("Lateral −Y", "Nuevos_casos/Y_menos"),
    ("Diagonal XY", "Nuevos_casos/Diagonal_XY"),
    ("Vertical 2 g", "Nuevos_casos/Vertical_2g"),
)
SONDAS = tuple(
    f"{placa}_{lado}_{letra}_{solido}"
    for placa, lado, letra, solido in itertools.product(
        ("TA01", "TA02", "TA03"), "ID", "ABC", "12"
    )
)
ESCALA = Normalize(0, 6)
PALETA = plt.get_cmap("cividis")


def leer_sondas():
    tensiones = []
    posiciones = None
    for _, caso in CASOS:
        ubicacion = Path(caso)
        archivo = ESTUDIO / ubicacion.parent / f"R07_sondas_{ubicacion.name}.csv"
        with archivo.open(encoding="utf-8-sig", newline="") as entrada:
            next(entrada)
            filas = {
                f["Name"].split(",", 1)[0]: f
                for f in csv.DictReader(entrada, skipinitialspace=True)
            }
        if set(filas) != set(SONDAS):
            raise ValueError(f"El conjunto de sondas de {archivo.name} difiere del esperado.")
        xyz = np.array([[float(filas[s][eje]) for eje in "XYZ"] for s in SONDAS])
        if posiciones is not None and not np.array_equal(xyz, posiciones):
            raise ValueError(f"Las coordenadas cambian en {archivo.name}.")
        posiciones = xyz
        tensiones.append([float(filas[s]["Von Mises"]) for s in SONDAS])
    return np.array(tensiones), posiciones


def mapa_por_caso(tensiones, salida):
    fig = plt.figure(figsize=(6.7, 3.08))
    eje = fig.add_axes((.17, .31, .70, .57))
    mapa = eje.pcolormesh(tensiones, cmap=PALETA, norm=ESCALA,
                         edgecolors="white", linewidth=.35)
    eje.invert_yaxis()
    eje.set_yticks(np.arange(len(CASOS)) + .5, [c[0] for c in CASOS])
    etiquetas = [f"{letra}{solido}" for letra, solido in itertools.product("ABC", "12")]
    eje.set_xticks(np.arange(len(SONDAS)) + .5, etiquetas * 6, fontsize=7.5, rotation=45)
    eje.tick_params(length=0, pad=4)
    superior = eje.secondary_xaxis("top")
    superior.set_xticks(np.arange(3, len(SONDAS), 6),
                        [f"{placa} {lado}" for placa, lado in itertools.product(
                            ("TA01", "TA02", "TA03"), "ID")])
    superior.tick_params(length=0, pad=4)
    superior.spines["top"].set_visible(False)
    for division in range(6, len(SONDAS), 6):
        eje.axvline(division, lw=.65, color="#4e5961")
    for borde in eje.spines.values():
        borde.set_color("#4e5961")
        borde.set_linewidth(.55)

    eje.text(1.08, 1.04, "Máx. (MPa)", transform=eje.transAxes, ha="center")
    for fila, valores in enumerate(tensiones):
        columna = int(np.argmax(valores))
        eje.add_patch(Rectangle((columna + .08, fila + .08), .84, .84,
                                fill=False, edgecolor="#171d25", linewidth=.9))
        eje.text(1.08, fila + .5, f"{valores[columna]:.3f}".replace(".", ","),
                 transform=eje.get_yaxis_transform(), va="center", ha="center")
    barra = fig.add_axes((.32, .16, .39, .033))
    fig.colorbar(mapa, cax=barra, orientation="horizontal", ticks=range(7),
                 label="Tensión de von Mises (MPa)")
    fig.savefig(salida)
    plt.close(fig)


def proyectar_casco():
    """Lee por bloques las caras del recorte superior del casco nominal."""
    acimut, elevacion = np.deg2rad((-65, 49))
    direccion = np.array([np.cos(elevacion) * np.cos(acimut),
                          np.cos(elevacion) * np.sin(acimut), np.sin(elevacion)])
    horizontal = np.array([-np.sin(acimut), np.cos(acimut), 0])
    vertical = np.cross(direccion, horizontal)
    proyeccion = np.column_stack((horizontal, vertical, direccion))

    formato = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)),
                        ("atributo", "<u2")])
    inferior = np.array([-170, -150, 170])
    superior = np.array([198, 150, 225])
    vertices = []
    normales = []
    with ZipFile(ESTUDIO / "R07_FreeCAD_y_resultados_sin_CA03_CA04.zip") as archivo:
        with archivo.open("FreeCAD/R07_nominal.stl") as stl:
            cantidad = struct.unpack("<I", stl.read(84)[80:84])[0]
            for inicio in range(0, cantidad, 100_000):
                n = min(100_000, cantidad - inicio)
                caras = np.frombuffer(stl.read(n * formato.itemsize), formato)
                puntos = caras["vertices"]
                recorte = ((puntos >= inferior) & (puntos <= superior)).all(axis=(1, 2))
                vertices.append(puntos[recorte] @ proyeccion)
                normales.append(caras["normal"][recorte])

    caras = np.concatenate(vertices)
    normales = np.concatenate(normales)
    orden = np.argsort(caras[:, :, 2].mean(axis=1))
    iluminacion = np.clip(normales @ (0.72 * direccion + 0.28 * vertical), 0, 1)
    gris = .56 + .32 * iluminacion[orden]
    return proyeccion, caras[orden, :, :2], np.column_stack((gris, gris, gris))


def mapa_del_casco(tensiones, posiciones, salida):
    proyeccion, superficie, color_casco = proyectar_casco()
    puntos = posiciones @ proyeccion[:, :2]
    minimos = superficie.min(axis=(0, 1))
    maximos = superficie.max(axis=(0, 1))
    critica = int(np.argmax(tensiones))
    fig, ejes = plt.subplots(1, 2, figsize=(6.7, 2.82))
    fig.subplots_adjust(left=.02, right=.98, top=.89, bottom=.25, wspace=.05)
    for lado, (eje, titulo) in enumerate(zip(ejes, ("Placas TA01 a TA03", "Costados CH03I y CH03D"))):
        eje.add_collection(PolyCollection(superficie, facecolors=color_casco,
                                           edgecolors="none", rasterized=True))
        seleccion = slice(lado, None, 2)
        eje.scatter(*puntos[seleccion].T, c=tensiones[seleccion], cmap=PALETA,
                    norm=ESCALA, s=32, edgecolors="white", linewidth=.7, zorder=3)
        if critica % 2 == lado:
            x, y = puntos[critica]
            eje.scatter([x], [y], s=69, facecolors="none", edgecolors="#222222",
                        linewidth=.9, zorder=4)
            eje.annotate(
                f"{SONDAS[critica]}\n{tensiones[critica]:.3f} MPa".replace(".", ","),
                (x, y), xytext=(50, 38), textcoords="offset points", ha="center",
                arrowprops={"arrowstyle": "-", "lw": .65, "color": "#222222"},
                bbox={"facecolor": "white", "edgecolor": "none", "pad": 1},
                zorder=5,
            )
        eje.set_title(titulo, fontsize=10, pad=3)
        eje.set_xlim(minimos[0] - 6, maximos[0] + 6)
        eje.set_ylim(minimos[1] - 5, maximos[1] + 13)
        eje.set_aspect("equal")
        eje.set_axis_off()

    origen = minimos + (26, 17)
    for etiqueta, vector, alineacion in zip("XYZ", proyeccion[:, :2], ("left", "left", "right")):
        extremo = origen + 41 * vector
        ejes[0].annotate("", extremo, origen,
                         arrowprops={"arrowstyle": "->", "color": "#222222", "lw": .7})
        ejes[0].text(*extremo, etiqueta, ha=alineacion, va="bottom", fontsize=8)

    barra = fig.add_axes((.33, .155, .34, .034))
    fig.colorbar(plt.cm.ScalarMappable(norm=ESCALA, cmap=PALETA), cax=barra,
                 orientation="horizontal", ticks=range(7), label="Tensión de von Mises (MPa)")
    fig.savefig(salida, dpi=240)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--salida", type=Path, default=RAIZ / "docs/figuras/mecanica")
    salida = parser.parse_args().salida
    salida.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif"],
                         "font.size": 9.5, "pdf.fonttype": 42, "axes.unicode_minus": False})
    tensiones, posiciones = leer_sondas()
    mapa_por_caso(tensiones, salida / "sondas_von_mises_casos.pdf")
    mapa_del_casco(tensiones[-1], posiciones, salida / "sondas_von_mises_casco_2g.pdf")
    print(f"{tensiones.size} lecturas. Máximo {tensiones.max():.5f} MPa.")


if __name__ == "__main__":
    main()
