"""Cotejo discreto entre mallas de los eslabones y las dos cunas del cupón."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from planificar_brazo import ET, SALIDA, URDF, datos_urdf, leer_json, vector
from cad.orugas6r.simulacion import cadena
from verificar_brazo import leer_csv, vectores

FACETA_STL = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("atributos", "<u2")])


def puntos(modelo, i):
    link = modelo.find(f"./joint[@name='j{i}']/child").get("link")
    piezas = []
    for visual in modelo.findall(f"./link[@name='{link}']/visual"):
        mesh = visual.find("geometry/mesh")
        if mesh is None:
            continue
        ruta = URDF.parent / mesh.get("filename")
        bruto = np.fromfile(ruta, offset=84, dtype=FACETA_STL)["vertices"].reshape(-1, 3)
        corte = max(1, len(bruto) // 4000)
        v = bruto[np.unique(np.r_[np.arange(0, len(bruto), corte), np.argmin(bruto, axis=0),
                                  np.argmax(bruto, axis=0)])]
        tf = visual.find("origin")
        if tf is not None:
            v = Rotation.from_euler("xyz", vector(tf.get("rpy", "0 0 0"))).apply(v)
            v += vector(tf.get("xyz", "0 0 0"))
        piezas.append(v)
    return np.vstack(piezas)


def validar(salida):
    escena = leer_json(salida / "escena.json")
    tabla = leer_csv(salida / "multibody_brazo.csv")
    q = vectores(tabla, [f"q{j}_rad" for j in range(1, 7)])
    modelo = ET.parse(URDF).getroot()
    articulaciones, _ = datos_urdf(modelo)
    cuerpos = [puntos(modelo, j) for j in range(1, 7)]
    rotacion = Rotation.from_euler("z", escena["yaw_base_rad"]).as_matrix()
    origen = np.asarray(escena["origen_mundo_m"])
    apo = [(a["nombre"], (np.asarray(a["centro_m"]) - origen) @ rotacion,
            np.asarray(a["dimensiones_m"]) / 2) for a in escena["soportes"]]
    observaciones = {}
    # Se examinan las poses recogidas a 50 Hz y los vértices muestreados.
    for t, qs in zip(tabla["t_s"], q, strict=True):
        posicion, orientacion, _ = cadena(qs, articulaciones)
        for j, (v, p, r) in enumerate(zip(cuerpos, posicion, orientacion, strict=True), 1):
            v_b = v @ r.T + p
            for nombre, centro, semiejes in apo:
                separacion = float(np.max(abs(v_b - centro) - semiejes, axis=1).min())
                clave = f"j{j}_{nombre}"
                if clave not in observaciones or separacion < observaciones[clave]["separacion_envolvente_m"]:
                    observaciones[clave] = {"separacion_envolvente_m": separacion, "t_s": float(t)}
    critico = min(observaciones, key=lambda clave: observaciones[clave]["separacion_envolvente_m"])
    resumen = {"muestras": len(q), "vertices_por_eslabon": [len(c) for c in cuerpos],
               "criterio": "Menor separacion L-infinito firmada de vértices muestreados a la caja.",
               "minimo_global": {"zona": critico, **observaciones[critico]}, "por_zona": observaciones}
    (salida / "holgura_soportes.json").write_text(json.dumps(resumen, ensure_ascii=False, indent=2) + "\n",
                                                encoding="utf-8")
    print(json.dumps(resumen["minimo_global"], ensure_ascii=False))
    assert resumen["minimo_global"]["separacion_envolvente_m"] > 0., "Interferencia discreta con las cunas."


if __name__ == "__main__":
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--salida", type=Path, default=SALIDA)
    validar(arg.parse_args().salida)
