"""Ruta local por ocupación y reserva radiológica durante el lazo de AETHER."""

import json
from math import atan2, hypot
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mision_m16"))
from supervisor import Supervisor


def valores(elemento, etiqueta, predeterminado):
    texto = elemento.findtext(etiqueta)
    return np.fromstring(texto, sep=" ") if texto else np.asarray(predeterminado)


class Ocupacion:
    """Rasteriza el piso y la geometría conocida. Integra retornos desconocidos."""

    def __init__(self, sdf, resolucion=0.06, radio=0.325):
        self.paso, self.radio = resolucion, radio
        self.x = np.arange(-.9, 12., resolucion)
        self.y = np.arange(-.1, 11.65, resolucion)
        self.xx, self.yy = np.meshgrid(self.x, self.y)
        self.forma = self.xx.shape
        suelo = np.zeros(self.forma, dtype=bool)
        solido = np.zeros_like(suelo)
        mundo = ET.parse(sdf)
        for modelo in mundo.findall("./world/model"):
            nombre = modelo.get("name", "")
            if nombre == "aether" or nombre.startswith(("interferencia", "obstaculo", "m20_", "m23_")):
                continue
            pose = valores(modelo, "pose", [0.] * 6)
            for bloque in modelo.findall("./link/collision/geometry/box"):
                lado = valores(bloque, "size", [0.] * 3)
                area = (abs(self.xx - pose[0]) <= lado[0] / 2) & (abs(self.yy - pose[1]) <= lado[1] / 2)
                if nombre.startswith(("losa", "plataforma_lecho")):
                    suelo |= area
                elif pose[2] + lado[2] / 2 > .015 and pose[2] - lado[2] / 2 < .65:
                    solido |= area
            unidad = modelo.findtext("./link/collision/geometry/mesh/uri")
            if unidad and nombre.startswith("muro_"):
                vertices = np.array([np.fromstring(linea.split("vertex", 1)[1], sep=" ")
                                     for linea in (sdf.parent / unidad).read_text().splitlines()
                                     if linea.strip().startswith("vertex ")]) + pose[:3]
                for a, b, c in vertices.reshape(-1, 3, 3):
                    if not np.allclose([a[2], b[2], c[2]], vertices[:, 2].min()):
                        continue
                    signos = [(q[0] - p[0]) * (self.yy - p[1]) - (q[1] - p[1]) * (self.xx - p[0])
                              for p, q in ((a, b), (b, c), (c, a))]
                    solido |= np.logical_and.reduce([s >= -1e-8 for s in signos]) | np.logical_and.reduce(
                        [s <= 1e-8 for s in signos])
        self.estatico = solido | ~suelo
        self.distancia = distance_transform_edt(~self.estatico) * self.paso
        self.detectado = np.zeros_like(self.estatico)
        self.confirmaciones = np.zeros(self.forma, dtype=np.uint8)
        self.ultimo_retorno = np.full(self.forma, -np.inf)
        self.sello_lidar = -np.inf
        lidar = mundo.find(".//sensor[@name='lidar']")
        self.lidar = valores(lidar, "pose", [0.] * 6)
        limites = [float(lidar.findtext(f"lidar/scan/horizontal/{n}")) for n in ("min_angle", "max_angle")]
        self.angulos = np.linspace(*limites, 91)
        ii, jj = np.indices(self.forma)
        aristas = []
        for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
            i, j = ii + di, jj + dj
            dentro = (i >= 0) & (i < self.forma[0]) & (j >= 0) & (j < self.forma[1])
            u = np.flatnonzero(dentro)
            v = np.ravel_multi_index((i[dentro], j[dentro]), self.forma)
            aristas.append((u, v, np.full(len(u), hypot(di, dj) * self.paso)))
        self.u, self.v, self.largo = [np.concatenate(a) for a in zip(*aristas)]
        self.actualizar_grafo()

    def indice(self, puntos):
        puntos = np.asarray(puntos)
        ij = np.rint((puntos[..., ::-1] - [self.y[0], self.x[0]]) / self.paso).astype(int)
        return np.clip(ij, 0, np.asarray(self.forma) - 1)

    def punto(self, id_celda):
        i, j = np.unravel_index(id_celda, self.forma)
        return np.stack((self.x[j], self.y[i]), axis=-1)

    def observar(self, pose, rangos, sello):
        if sello <= self.sello_lidar + 1e-8:
            return
        self.sello_lidar = sello
        rangos = np.asarray(rangos)
        validos = np.isfinite(rangos) & (rangos >= .04) & (rangos < 4.)
        yaw = pose[3]
        c, s = np.cos(yaw), np.sin(yaw)
        sx = pose[0] + c * self.lidar[0] - s * self.lidar[1]
        sy = pose[1] + s * self.lidar[0] + c * self.lidar[1]
        a = self.angulos[validos] + yaw + self.lidar[5]
        xy = np.column_stack((sx + rangos[validos] * np.cos(a), sy + rangos[validos] * np.sin(a)))
        ij = np.unique(self.indice(xy), axis=0)
        i, j = ij.T
        nuevo = (self.distancia[i, j] > .15) & ~self.detectado[i, j]
        i, j = i[nuevo], j[nuevo]
        reciente = sello - self.ultimo_retorno[i, j] <= .65
        self.confirmaciones[i, j] = np.where(reciente, self.confirmaciones[i, j] + 1, 1)
        self.ultimo_retorno[i, j] = sello
        confirma = self.confirmaciones[i, j] >= 3
        if np.any(confirma):
            self.detectado[i[confirma], j[confirma]] = True
            self.actualizar_grafo()

    def actualizar_grafo(self):
        self.distancia_actual = distance_transform_edt(~(self.estatico | self.detectado)) * self.paso
        self.libre = self.distancia_actual >= self.radio
        valido = self.libre.flat[self.u] & self.libre.flat[self.v]
        diag = self.largo > self.paso * 1.1
        iu, ju = np.unravel_index(self.u[diag], self.forma)
        iv, jv = np.unravel_index(self.v[diag], self.forma)
        valido[diag] &= self.libre[iu, jv] & self.libre[iv, ju]
        self.aristas = self.u[valido], self.v[valido], self.largo[valido]
        self.cache = {}

    def libre_segmento(self, a, b):
        n = max(2, int(np.ceil(np.linalg.norm(b - a) / (self.paso * .45))) + 1)
        return bool(np.min(self.claro(np.linspace(a, b, n))) >= self.radio)

    def claro(self, xy):
        coordenadas = (np.atleast_2d(xy)[:, ::-1] - [self.y[0], self.x[0]]) / self.paso
        return map_coordinates(self.distancia_actual, coordenadas.T, order=1, mode="constant", cval=0.)

    def anclar(self, punto):
        i, j = self.indice(punto)
        if self.libre[i, j]:
            return np.ravel_multi_index((i, j), self.forma)
        if self.claro(punto)[0] < self.radio:
            return None
        vecinos = [(a, b) for a in range(max(0, i-1), min(self.forma[0], i+2))
                    for b in range(max(0, j-1), min(self.forma[1], j+2)) if self.libre[a, b]]
        ids = [np.ravel_multi_index(ij, self.forma) for ij in vecinos]
        validos = [k for k in ids if self.libre_segmento(punto, self.punto(k))]
        return min(validos, key=lambda k: np.linalg.norm(punto-self.punto(k))) if validos else None

    def trayecto(self, inicio, llegada, peso=None):
        origen, meta = self.anclar(inicio), self.anclar(llegada)
        if origen is None or meta is None:
            return None
        if origen == meta:
            return np.asarray([inicio, llegada]) if self.libre_segmento(inicio, llegada) else None
        if peso is None and np.min(self.claro(np.linspace(inicio, llegada,
                 max(2, int(np.linalg.norm(llegada-inicio)/.025))))) >= self.radio + .04:
            return np.asarray([inicio, llegada])
        clave = (int(meta), peso is not None)
        if clave not in self.cache:
            u, v, largo = self.aristas
            separacion = np.minimum(self.distancia_actual.flat[u], self.distancia_actual.flat[v])
            cercania = .65 * np.exp(-(separacion-self.radio)/.12)
            costo = largo * (1 + cercania)
            if peso is not None:
                costo += largo * .5 * (peso[u] + peso[v])
            n = self.libre.size
            grafo = csr_matrix((costo, (u, v)), shape=(n, n))
            distancia, previos = dijkstra(grafo, directed=False, indices=meta, return_predecessors=True)
            self.cache[clave] = distancia, previos
        distancia, previos = self.cache[clave]
        if not np.isfinite(distancia[origen]):
            return None
        celdas = [origen]
        while celdas[-1] != meta:
            celdas.append(previos[celdas[-1]])
        puntos = self.punto(np.asarray(celdas))
        puntos = np.vstack((inicio, puntos, llegada))
        celdas = [origen, *celdas, meta]
        indices = [0]
        for k in range(2, len(puntos)):
            a = indices[-1]
            total = max(2, int(np.linalg.norm(puntos[k]-puntos[a])/.025) + 1)
            cand = np.linspace(puntos[a], puntos[k], total)
            referencia = min(.04 + self.radio, np.min(self.claro(puntos[a:k+1])))
            directo = np.min(self.claro(cand)) >= referencia - 1e-8
            if directo and peso is not None:
                # Evita que un atajo atraviese una banda más intensa del mapa.
                i, j = self.indice(np.linspace(puntos[a], puntos[k], 9)).T
                directo = np.max(peso.reshape(self.forma)[i, j]) <= 1.15 * np.max(peso[celdas[a:k+1]]) + .01
            if not directo:
                indices.append(k - 1)
        indices.append(len(puntos) - 1)
        return puntos[indices]


def con_rumbo(trayecto, rumbo):
    resultado = []
    anteriores = np.diff(trayecto, axis=0)
    for punto, (dx, dy) in zip(trayecto[1:], anteriores, strict=True):
        resultado.append((punto[0], punto[1], atan2(dy, dx)))
    return resultado[:-1] + [(*resultado[-1][:2], rumbo)] if resultado else []


class SupervisorRuta(Supervisor):
    def __init__(self, config, dosimetro, sdf):
        super().__init__(config, dosimetro)
        self.malla = Ocupacion(sdf)
        pose = np.column_stack((self.malla.xx.ravel(), self.malla.yy.ravel(),
                               np.zeros(self.malla.libre.size), np.zeros(self.malla.libre.size)))
        tasas = self.dosimetro.tasas(pose)
        self.peso = 25. * np.nan_to_num(np.max(tasas / self.limite, axis=1), nan=10.)
        self.correccion = 1.
        self.local = None
        self.alternativas = []
        self.bloqueo = False

    def reserva(self, pose, metas, tasa):
        if len(metas) == 0:
            return super().reserva(pose, metas, tasa)
        inicio = np.asarray(pose[:2])
        regreso = []
        for meta in metas:
            tramo = self.malla.trayecto(inicio, np.asarray(meta[:2]))
            if tramo is None:
                return np.full_like(self.limite, np.inf)
            regreso.extend(con_rumbo(tramo, meta[2]))
            inicio = np.asarray(meta[:2])
        return self.correccion * super().reserva(pose, regreso, tasa)

    def elegir_avance(self, pose, anteriores, meta):
        self.local, self.alternativas, self.bloqueo = None, [], False
        inicio = np.asarray(pose[:2])
        opciones = []
        for nombre, pesos in (("distancia", None), ("menor_exposicion", self.peso)):
            linea = self.malla.trayecto(inicio, np.asarray(meta[:2]), pesos)
            if linea is None or any(np.array_equal(linea, op[1]) for op in opciones):
                continue
            pendiente = self.cfg["anticipacion_m"]
            prefijo = [linea[0]]
            for a, b in zip(linea[:-1], linea[1:], strict=True):
                d = np.linalg.norm(b-a)
                if d >= pendiente and d > 0:
                    prefijo.append(a + (b-a)*(pendiente/d))
                    break
                pendiente -= d
                prefijo.append(b)
            rumbo = atan2(*(prefijo[-1] - prefijo[-2])[::-1]) if len(prefijo) > 1 else pose[3]
            fin = (*prefijo[-1], pose[2], rumbo)
            etapas = con_rumbo(np.asarray(prefijo), rumbo)
            reserva = self.reserva(fin, anteriores, self.dosimetro.tasas(fin))
            u = [float(np.max((self.acum + self.correccion*self.coste(pose, etapas, v) + reserva) / self.limite))
                 for v in (self.crucero, self.rapida)]
            largo = float(np.linalg.norm(np.diff(linea, axis=0), axis=1).sum())
            opciones.append((nombre, linea, u, largo))
        self.bloqueo = not opciones
        elegibles = [op for op in opciones if np.isfinite(op[2][1]) and op[2][1] <= 1.]
        for nombre, linea, u, largo in opciones:
            self.alternativas.append(dict(nombre=nombre, xy=linea.tolist(), largo_m=largo,
                                          uso=[x if np.isfinite(x) else None for x in u]))
        if not elegibles:
            u = min((op[2] for op in opciones), default=[np.inf, np.inf], key=lambda x: x[1])
            return False, 0., u[1], *u
        nombre, linea, u, _ = min(elegibles, key=lambda op: op[3] + 8. * op[2][1])
        self.local = nombre, linea
        lenta = u[0] <= self.cfg["umbral_acelerar"]
        return True, self.crucero if lenta else self.rapida, u[0 if lenta else 1], *u

    def telemetria_ruta(self):
        return {"rutas_m20": json.dumps(self.alternativas), "ruta_elegida_m20": self.local[0] if self.local else "",
                "factor_campo_m20": self.correccion, "celdas_lidar_m20": int(self.malla.detectado.sum())}
