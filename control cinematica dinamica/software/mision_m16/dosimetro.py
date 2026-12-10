"""Dosimetría virtual de AETHER a partir del campo OpenMC nativo del JS6300."""

import json
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.interpolate import RegularGridInterpolator
from scipy.ndimage import maximum_filter


DOSIMETRO_XYZ_M = (0.155, -0.075, 0.270)
_COMPONENTES_M12 = (
    Path(__file__).resolve().parents[2] / "estudios/js6300_m12/misiones_m12.json"
)
_A_GY = 1e-6


@dataclass(frozen=True)
class MuestraDosis:
    """Tasas para el dosímetro y los componentes, con soporte de la malla."""

    media_Gy_s: np.ndarray
    sigma_Gy_s: np.ndarray
    cota_Gy_s: np.ndarray
    soporte: np.ndarray


class Dosimetro:
    """Consulta el campo de Gy(Si) por segundo en centros rígidos de la base.

    La pose es (x, y, z, guiñada) en el marco del mundo, con metros y radianes.
    `offsets_m` asigna nombres a posiciones (x, y, z) en base_link. Se añaden
    un dosímetro externo virtual y los centros de los módulos M12 por defecto.
    La cota de control usa media + k_sigma·σ, con respaldo vecinal en
    celdas sin puntaje. El respaldo constante opcional es una hipótesis de
    escenario. Carece de valor de calificación.
    """

    def __init__(
        self,
        archivo_npz: Path | str,
        offsets_m: Mapping | None = None,
        k_sigma: float = 2.0,
        tasa_sin_soporte_Gy_s: float | None = None,
        pasadas_vecinales: int = 3,
    ):
        if not np.isfinite(k_sigma) or k_sigma < 0:
            raise ValueError("k_sigma debe ser finito y no negativo")
        if not isinstance(pasadas_vecinales, int) or pasadas_vecinales < 0:
            raise ValueError("pasadas_vecinales debe ser un entero no negativo")
        if tasa_sin_soporte_Gy_s is not None and (
            not np.isfinite(tasa_sin_soporte_Gy_s) or tasa_sin_soporte_Gy_s <= 0
        ):
            raise ValueError("La tasa de respaldo debe ser finita y positiva")

        if offsets_m is None:
            offsets_m = json.loads(_COMPONENTES_M12.read_text(encoding="utf-8"))[
                "componentes"
            ]
        offsets = {"dosimetro": DOSIMETRO_XYZ_M, **offsets_m}
        self.nombres = tuple(offsets)
        self.offsets_m = np.asarray(tuple(offsets.values()), dtype=float)
        if self.offsets_m.shape != (len(self.nombres), 3) or not np.all(
            np.isfinite(self.offsets_m)
        ):
            raise ValueError("Cada punto de dosis debe tener tres coordenadas finitas")

        with np.load(archivo_npz, allow_pickle=False) as campo:
            self.bordes_zxy_m = tuple(campo[k] for k in ("z_m", "x_m", "y_m"))
            media = campo["tasa_uGy_s"] * _A_GY
            sigma = campo["sigma_uGy_s"] * _A_GY
        if any(
            b.ndim != 1
            or b.size < 2
            or not np.all(np.isfinite(b))
            or np.any(np.diff(b) <= 0)
            for b in self.bordes_zxy_m
        ):
            raise ValueError("Los bordes de la malla deben ser finitos y crecientes")
        dimensiones = tuple(b.size - 1 for b in self.bordes_zxy_m)
        if any(
            a.shape != dimensiones or np.any(a < 0) or not np.all(np.isfinite(a))
            for a in (media, sigma)
        ):
            raise ValueError("La malla o las tasas de OpenMC son inválidas")

        self._centros = tuple((b[:-1] + b[1:]) / 2 for b in self.bordes_zxy_m)
        self._usar_respaldo = tasa_sin_soporte_Gy_s is not None
        nativo = (media > 0) | (sigma > 0)
        envolvente = media + k_sigma * sigma
        for _ in range(pasadas_vecinales):
            vacio = envolvente == 0
            envolvente[vacio] = maximum_filter(envolvente, size=3, mode="constant")[
                vacio
            ]
        vecinal_o_nativo = (envolvente > 0) | nativo
        if self._usar_respaldo:
            envolvente[~vecinal_o_nativo] = tasa_sin_soporte_Gy_s
        self.resumen_campo = {
            "dimensiones_zxy": dimensiones,
            "celdas_nativas": int(nativo.sum()),
            "celdas_respaldo_vecinal": int((vecinal_o_nativo & ~nativo).sum()),
            "celdas_sin_soporte": int((~vecinal_o_nativo).sum()),
            "k_sigma": k_sigma,
            "pasadas_vecinales": pasadas_vecinales,
            "tasa_sin_soporte_Gy_s": tasa_sin_soporte_Gy_s,
        }
        magnitudes = np.stack(
            (media, sigma, envolvente, nativo, vecinal_o_nativo), axis=-1
        )
        self._interpolar = RegularGridInterpolator(
            self._centros, magnitudes, bounds_error=False, fill_value=np.nan
        )

    def puntos_mundo(self, pose):
        """Transforma las posiciones fijas de base_link al marco del mundo."""
        pose = np.asarray(pose, dtype=float)
        if pose.ndim == 0 or pose.shape[-1] != 4:
            raise ValueError("La pose debe contener x, y, z y guiñada")
        x, y, z, yaw = np.moveaxis(pose[..., None, :], -1, 0)
        dx, dy, dz = self.offsets_m.T
        c, s = np.cos(yaw), np.sin(yaw)
        return np.stack((x + c * dx - s * dy, y + s * dx + c * dy, z + dz), axis=-1)

    def medir(self, pose):
        """Devuelve media, σ interpolada, cota de control y soporte por punto.

        Soporte 3: solo tally nativo. Soporte 2: incluye máximo vecinal.
        Soporte 1: incluye la tasa de respaldo del escenario. Soporte 0:
        fuera de malla o falta tasa de respaldo en una celda sin soporte.
        Media y σ quedan sin valor si el soporte no es íntegramente nativo.
        """
        puntos = self.puntos_mundo(pose)[..., [2, 0, 1]]
        valido = np.all(np.isfinite(puntos), axis=-1)
        for i, bordes in enumerate(self.bordes_zxy_m):
            coord = puntos[..., i]
            valido &= (coord >= bordes[0]) & (coord <= bordes[-1])
            centros = self._centros[i]
            puntos[..., i] = np.clip(coord, centros[0], centros[-1])
        media, sigma, cota, nativo, vecinal = np.moveaxis(
            self._interpolar(puntos), -1, 0
        )
        es_nativo = valido & (nativo >= 1 - 1e-12)
        tiene_vecinal = valido & (vecinal >= 1 - 1e-12)
        soporte = np.select(
            (es_nativo, tiene_vecinal, valido & self._usar_respaldo),
            (3, 2, 1),
            default=0,
        ).astype(np.uint8)
        return MuestraDosis(
            media_Gy_s=np.where(es_nativo, media, np.nan),
            sigma_Gy_s=np.where(es_nativo, sigma, np.nan),
            cota_Gy_s=np.where(soporte != 0, cota, np.nan),
            soporte=soporte,
        )

    def tasas(self, pose):
        """Tasas de control en Gy(Si)/s. Un valor NaN invalida el punto."""
        return self.medir(pose).cota_Gy_s
