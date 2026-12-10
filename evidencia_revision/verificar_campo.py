"""Recalcula la cobertura y las tasas de mapa con NumPy y SciPy."""

import csv
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import RegularGridInterpolator
from scipy.ndimage import maximum_filter


BASE = Path(__file__).resolve().parent


def cotejar_mapa(caso, interpolar, centros, bordes, montajes):
    ruta = BASE / "mision" / caso / "supervisor.csv"
    with ruta.open(encoding="utf-8", newline="") as archivo:
        datos = list(csv.DictReader(archivo))
    x, y, z, psi = np.array([
        [float(r[k]) for k in ("x_m", "y_m", "z_m", "yaw_rad")] for r in datos
    ]).T[:, :, None]
    dx, dy, dz = np.asarray(list(montajes.values())).T
    consulta = np.stack((
        z + dz,
        x + dx * np.cos(psi) - dy * np.sin(psi),
        y + dx * np.sin(psi) + dy * np.cos(psi),
    ), axis=-1)
    valida = np.ones(consulta.shape[:-1], dtype=bool)
    for j, (borde, centro) in enumerate(zip(bordes, centros, strict=True)):
        valida &= (consulta[..., j] >= borde[0]) & (consulta[..., j] <= borde[-1])
        consulta[..., j] = np.clip(consulta[..., j], centro[0], centro[-1])
    tasas, nativo, vecinal = np.moveaxis(interpolar(consulta), -1, 0)
    soporte = np.select((valida & (nativo >= 1-1e-12), valida & (vecinal >= 1-1e-12), valida), (3, 2, 1))
    for j, c in enumerate(montajes):
        np.testing.assert_allclose(tasas[:, j], [float(r[f"tasa_mapa_{c}_Gy_s"]) for r in datos], atol=1e-12, rtol=0)
        np.testing.assert_array_equal(soporte[:, j], [int(r[f"soporte_{c}"]) for r in datos])
    print(f"{caso}: cotejadas {len(datos)*len(montajes)} tasas de mapa y sus códigos de soporte.")


def main():
    with np.load(BASE / "campo/recinto_elevado.npz", allow_pickle=False) as datos:
        bordes = [datos[k] for k in ("z_m", "x_m", "y_m")]
        mu = datos["tasa_uGy_s"] * 1e-6
        sigma = datos["sigma_uGy_s"] * 1e-6
    nativo = (mu > 0) | (sigma > 0)
    assert np.count_nonzero(nativo) == 23829 and mu.size == 38232
    print(f"Elevada: {nativo.sum()}/{mu.size}, mediana {np.median(sigma[nativo]/mu[nativo])*100:.6f} %.")
    with np.load(BASE / "campo/recinto_sumergido.npz", allow_pickle=False) as datos:
        assert np.count_nonzero(datos["tasa_uGy_s"]) == 0
    with np.load(BASE / "campo/piscina_sumergida.npz", allow_pickle=False) as datos:
        assert np.count_nonzero(datos["tasa_Gy_h"]) == 920 and datos["tasa_Gy_h"].size == 2002
    print("Sumergida: 0 en aire y 920/2002 celdas positivas en la piscina.")
    centros = [(b[1:] + b[:-1])/2 for b in bordes]
    envolvente = mu + 2 * sigma
    for _ in range(3):
        vacio = envolvente == 0
        envolvente[vacio] = maximum_filter(envolvente, size=3, mode="constant")[vacio]
    vecinal = (envolvente > 0) | nativo
    envolvente[~vecinal] = .001
    interp = RegularGridInterpolator(centros, np.stack((envolvente, nativo, vecinal), axis=-1))
    montajes = json.loads((BASE / "campo/montajes_m.json").read_text())
    for caso in ("estacion", "ruta"):
        cotejar_mapa(caso, interp, centros, bordes, montajes)


if __name__ == "__main__":
    main()
