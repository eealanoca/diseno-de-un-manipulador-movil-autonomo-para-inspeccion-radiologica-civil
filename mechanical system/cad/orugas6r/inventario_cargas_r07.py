"""Calcula fuerzas y momentos de masa propia en las posiciones CAD de R07."""
from __future__ import annotations

import argparse
from collections import Counter
import csv
from dataclasses import dataclass
from hashlib import file_digest
import json
from pathlib import Path
import os
import sys

import numpy as np


ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
G = 9.80665
METRICAS = ("fuerza_N", "momento_centro_Nm", "momento_marco_Nm")
REGIMENES = ("estatico", "dinamico")


def leer_json(ruta):
    return json.loads(ruta.read_text(encoding="utf-8"))


def escribir_csv(ruta, claves, filas):
    with ruta.open("w", encoding="utf-8", newline="") as archivo:
        escritor = csv.writer(archivo)
        escritor.writerow(claves)
        escritor.writerows(filas)


def leer_csv(ruta):
    with ruta.open(encoding="utf-8", newline="") as archivo:
        return list(csv.DictReader(archivo))


def huella(ruta):
    with ruta.open("rb") as archivo:
        return file_digest(archivo, "sha256").hexdigest()


@dataclass(frozen=True)
class Estado:
    caso: str
    archivo: str
    fila: int
    regimen: str
    t_s: float | None
    q: np.ndarray
    qd: np.ndarray
    qdd: np.ndarray
    carga: float
    apoyos: bool = False
    inclinacion: tuple[float, float] = (0., 0.)
    aceleracion_base: tuple[float, float, float] = (0., 0., 0.)
    omega_z: float = 0.
    alfa_z: float = 0.
    impacto: bool = False

    @property
    def gravedad(self):
        p, b = self.inclinacion
        return G * np.array([np.sin(p), np.sin(b)*np.cos(p), np.cos(p)*np.cos(b)])


def armar_estados(salida, config, mision, impacto, orugas):
    def juntas(fila):
        return tuple(np.array([float(fila[f"q{deriv}{i}_{unidad}"]) for i in range(1, 7)])
                     for deriv, unidad in (("", "rad"), ("d", "rad_s"), ("dd", "rad_s2")))

    def brazo(archivo, caso, regimen, carga, apoyos, *, impacto=False, inclinacion=(0., 0.)):
        nulos = np.zeros(6)
        for i, fila in enumerate(leer_csv(salida / archivo), 2):
            q, qd, qdd = juntas(fila)
            if regimen == "estatico":
                qd = qdd = nulos
            yield Estado(caso, str(archivo), i, regimen, float(fila["t_s"]), q, qd, qdd, carga, apoyos,
                         inclinacion=inclinacion, impacto=impacto)

    carga = mision["carga_kg"]
    for caso, masa in (("Mesa estática nominal", carga),
                       ("Mesa sobrecarga estática", mision["comparacion_sobrecargas"]["estatica"]["masa_kg"])):
        yield from brazo("trayectoria_r07.csv", caso, "estatico", masa, True)
    for archivo, caso, peso, apoyos in (
        ("control_nominal_r07.csv", "Mesa Simscape", carga, False),
        ("control_par_externo_j2_r07.csv", "Mesa Simscape con par externo J2", carga, False),
        ("control_orientacion_r07.csv", "Ciclo espacial Simscape", carga, False),
        ("trayectoria_prueba_r07.csv", "Mesa sobrecarga dinámica",
         mision["comparacion_sobrecargas"]["dinamica"]["masa_kg"], True),
    ):
        yield from brazo(archivo, caso, "dinamico", peso, apoyos)

    estiba = np.deg2rad(config["estiba_deg"])
    nulos = np.zeros(6)
    archivo = "casos_transporte_r07.csv"
    for i, f in enumerate(leer_csv(salida / archivo), 2):
        if float(f["permitido"]) != 1:
            continue
        caso = f"Envolvente de tránsito · {f['caso']}"
        inclinacion = (float(f["cabeceo_rad"]), float(f["balanceo_rad"]))
        aceleracion = (float(f["ax_m_s2"]), float(f["ay_m_s2"]), 0.)
        regimen = "estatico" if f["caso"] == "parada" else "dinamico"
        yield Estado(caso, archivo, i, regimen, None, estiba, nulos, nulos, carga,
                     inclinacion=inclinacion, aceleracion_base=aceleracion, alfa_z=float(f["alfa_rad_s2"]))
    archivo = "referencia_transito_r07.csv"
    for i, f in enumerate(leer_csv(salida / archivo), 2):
        w = float(f["w_rad_s"])
        yield Estado(f"Ruta {f['escenario']} · {f['modo']}", archivo, i, "dinamico", float(f["t_s"]),
                     estiba, nulos, nulos, carga, aceleracion_base=(float(f["a_m_s2"]), float(f["v_m_s"])*w, 0.),
                     omega_z=w, alfa_z=float(f["alfa_rad_s2"]))
    if orugas:
        parametros = leer_json(orugas / "resumen_pendiente_r07.json")
        if parametros["revision"] != mision["revision"]:
            raise ValueError("La simulación de orugas corresponde a otra revisión.")
        masa = parametros["masa_traslado_kg"]
        for caso in parametros["casos"]:
            id_ = caso["caso"]
            archivo = str((orugas / f"pendiente_{id_}_r07.csv").relative_to(salida))
            datos = list(enumerate(leer_csv(salida / archivo), 2))
            inclinacion = (-np.deg2rad(caso["pendiente_deg"]), 0.)
            rangos = {operador(datos, key=lambda par: float(par[1]["fuerza_neta_N"]))[0]
                      for operador in (min, max)}
            # El máximo de una norma de una función afín está en un extremo
            # del intervalo. En estos casos solo varía la aceleración de base en x.
            for i in sorted(rangos):
                f = datos[i-2][1]
                yield Estado(f"Corte en pendiente · {id_}", archivo, i, "dinamico", float(f["t_s"]),
                             estiba, nulos, nulos, carga, inclinacion=inclinacion,
                             aceleracion_base=(float(f["fuerza_neta_N"])/masa, 0., 0.))
    if impacto:
        parametros = leer_json(impacto / "resumen_simscape_impacto_r07.json")
        entradas = leer_json(impacto / "entradas_corte_r07.json")
        if entradas["revision"] != mision["revision"]:
            raise ValueError("La simulación de impacto corresponde a otra revisión.")
        entradas = {c["id"]: c for c in entradas["configuracion"]}
        for caso in parametros["casos"]:
            id_, escenario = caso["caso"], caso["escenario"]
            archivo = (impacto / f"impacto_{id_}_{escenario}_r07.csv").relative_to(salida)
            gx, gy, gz = entradas[id_]["gravedad_equivalente_m_s2"]
            inclinacion = (np.arcsin(gx/G), np.arctan2(gy, gz))
            assert np.allclose([gx, gy, gz], Estado(
                "", "", 0, "dinamico", 0., estiba, nulos, nulos, carga, inclinacion=inclinacion).gravedad)
            yield from brazo(archivo, f"Impacto Simscape · {id_} · {escenario}", "dinamico",
                             carga, False, impacto=True, inclinacion=inclinacion)


def cinem_alcance(estado, datos):
    """Cinemática de ocho cuerpos en la base instantánea (x avance, z arriba)."""
    p = np.zeros((8, 3))
    rot = np.empty((8, 3, 3))
    w = np.zeros_like(p)
    alfa = np.zeros_like(p)
    a = np.zeros_like(p)
    rot[0] = np.eye(3)
    w[0, 2], alfa[0, 2] = estado.omega_z, estado.alfa_z
    a[0] = estado.aceleracion_base
    hijos = [*datos["juntas"], {"desplazamiento_m": [datos["tcp_m"], 0., 0.], "eje": [0., 0., 0.]}]
    for i, (junta, q, qd, qdd) in enumerate(zip(hijos, np.r_[estado.q, 0.], np.r_[estado.qd, 0.],
                                                  np.r_[estado.qdd, 0.]), start=1):
        anterior = i-1
        R = rot[anterior]
        d = R @ junta["desplazamiento_m"]
        eje_l = np.asarray(junta["eje"])
        eje = R @ eje_l
        ux, uy, uz = eje_l
        cruz = np.array([[0., -uz, uy], [uz, 0., -ux], [-uy, ux, 0.]])
        p[i] = p[anterior]+d
        rot[i] = R @ (np.eye(3)+np.sin(q)*cruz+(1-np.cos(q))*(cruz @ cruz))
        a[i] = a[anterior]+np.cross(alfa[anterior], d)+np.cross(w[anterior], np.cross(w[anterior], d))
        w[i] = w[anterior]+eje*qd
        alfa[i] = alfa[anterior]+np.cross(w[anterior], eje*qd)+eje*qdd
    return p, rot, w, alfa, a


def traslado_inercia(masas, distancias):
    rho2 = np.einsum("ni,ni->n", distancias, distancias)
    return masas[:, None, None] * (rho2[:, None, None]*np.eye(3) - np.einsum("ni,nj->nij", distancias, distancias))


def cotas(datos, valores):
    return {
        "masa_kg": abs(valores[0]-datos["masa"]),
        "centro_m": float(np.linalg.norm(valores[1]-datos["com"])),
        "inercia_kg_m2": float(np.linalg.norm(valores[2]-datos["inercia"])),
    }


class Inventario:
    def __init__(self, posiciones, datos):
        self.pos = posiciones
        self.masas = np.array([p["masa_kg"] for p in posiciones])
        self.centros = np.array([p["centro_m"] for p in posiciones])
        self.inercias = np.array([p["inercia_kg_m2"] for p in posiciones])
        self.fr_cuerpos = ["Base", *(j["nombre"] for j in datos["juntas"]), "Carga"]
        self.marcos = np.array([self.fr_cuerpos.index(p["cuerpo"]) for p in posiciones])
        self.centros_mesa = np.array([p.get("mesa", p)["centro_m"] for p in posiciones])
        self.inercias_mesa = np.array([p.get("mesa", p)["inercia_kg_m2"] for p in posiciones])
        self.grupos = list(dict.fromkeys(p["grupo"] for p in posiciones))
        self.idx_grupos = np.array([self.grupos.index(p["grupo"]) for p in posiciones])
        self.cargas = self.marcos == 7
        self.error_propiedades = {}
        for i, cuerpo in enumerate(self.fr_cuerpos):
            idx = self.marcos == i
            if i == 0:
                self.validar_propiedades("Base_apoyos_desplegados", datos["base_apoyos_desplegados"], idx,
                                         self.centros_mesa, self.inercias_mesa)
            self.validar_propiedades(cuerpo, datos["cuerpos"][cuerpo], idx, self.centros, self.inercias)
        self.picos_piezas = Picos(len(posiciones))
        self.picos_grupos = Picos(len(self.grupos))
        self.picos_total = Picos(1)
        self.picos_juntas = Picos(len(self.fr_cuerpos)-2, metricas=("fuerza_N", "momento_junta_Nm", "par_axial_Nm"))
        self.error_pe = dict(fuerza_N=0., momento_Nm=0., par_Nm=0.)

    def validar_propiedades(self, cuerpo, datos, idx, centros, inercias):
        m = self.masas[idx]
        c = centros[idx]
        centro = np.average(c, weights=m, axis=0)
        tensor = (inercias[idx]+traslado_inercia(m, c-centro)).sum(axis=0)
        self.error_propiedades[cuerpo] = cotas(datos, (m.sum(), centro, tensor))
        for valor in self.error_propiedades[cuerpo].values():
            assert valor < 1e-9, (cuerpo, self.error_propiedades[cuerpo])

    def resolver(self, estado, numero, datos, *, validar=False):
        from cad.orugas6r.mision_r04 import masa_carga
        from cad.orugas6r.simulacion import newton_euler

        p, R, w, alfa, a = cinem_alcance(estado, datos)
        centros, inercias = (self.centros_mesa, self.inercias_mesa) if estado.apoyos else (self.centros, self.inercias)
        escala = np.where(self.cargas, estado.carga/datos["cuerpos"]["Carga"]["masa"], 1.)
        i = self.marcos
        rot = R[i]
        radio = np.einsum("nij,nj->ni", rot, centros)
        omega = w[i]
        a_c = a[i]+np.cross(alfa[i], radio)+np.cross(omega, np.cross(omega, radio))
        fuerza = escala[:, None]*self.masas[:, None]*(a_c+estado.gravedad)
        tensor = (rot @ inercias @ rot.transpose((0, 2, 1))) * escala[:, None, None]
        M_c = np.einsum("nij,nj->ni", tensor, alfa[i])+np.cross(omega, np.einsum("nij,nj->ni", tensor, omega))
        M_marco = M_c+np.cross(radio, fuerza)
        M_B = M_c+np.cross(p[i]+radio, fuerza)
        if estado.impacto:
            # El portacarga tiene articulación elástica propia en este banco.
            # El resto de piezas conserva la cinemática articulada medida.
            for vector in (fuerza, M_c, M_marco):
                vector[self.cargas] = np.nan
        self.picos_piezas.agregar(estado.regimen, numero, (fuerza, M_c, M_marco))

        centros_b = p[i]+radio
        m_aj = self.masas*escala
        masa_grupo = np.bincount(self.idx_grupos, weights=m_aj)
        centro_grupo = np.zeros((len(self.grupos), 3))
        np.add.at(centro_grupo, self.idx_grupos, centros_b*m_aj[:, None])
        centro_grupo /= masa_grupo[:, None]
        M_cg = M_c+np.cross(centros_b-centro_grupo[self.idx_grupos], fuerza)
        matriz = np.stack((fuerza, M_cg, M_marco), axis=1)
        grupos = np.zeros((len(self.grupos), 3, 3))
        np.add.at(grupos, self.idx_grupos, matriz)
        self.picos_grupos.agregar(estado.regimen, numero, grupos.transpose((1, 0, 2)))
        if estado.impacto:
            # Las reacciones de junta de este ensayo se leen directamente
            # de Simscape, incluyendo el contacto. No son sumas de masa propia.
            return
        centro_masa = np.average(centros_b, axis=0, weights=m_aj)
        M_G = (M_c+np.cross(centros_b-centro_masa, fuerza)).sum(axis=0)
        self.picos_total.agregar(estado.regimen, numero, ([fuerza.sum(axis=0)], [M_G], [M_B.sum(axis=0)]))
        cuerpo_F = np.zeros((8, 3))
        cuerpo_M_B = np.zeros((8, 3))
        np.add.at(cuerpo_F, i, fuerza)
        np.add.at(cuerpo_M_B, i, M_B)
        fuerza_j = np.cumsum(cuerpo_F[:0:-1], axis=0)[::-1][:-1]
        momento_j = np.cumsum(cuerpo_M_B[:0:-1], axis=0)[::-1][:-1]-np.cross(p[1:7], fuerza_j)
        eje = np.einsum("nij,nj->ni", R[:6], [j["eje"] for j in datos["juntas"]])
        par_prop = np.einsum("ni,ni->n", eje, momento_j)
        self.picos_juntas.agregar(estado.regimen, numero, (fuerza_j, momento_j, par_prop[:, None]*eje))
        if validar:
            datos_masa = masa_carga(datos, estado.carga)
            reacciones = np.zeros((6, 3))
            momentos = np.zeros_like(reacciones)
            par, _, _ = newton_euler(estado.q, estado.qd, estado.qdd, datos_masa, reacciones=reacciones,
                                     momentos=momentos, gravedad=estado.gravedad)
            errores = (np.max(np.abs(fuerza_j-reacciones)), np.max(np.abs(momento_j-momentos)),
                       np.max(np.abs(par_prop-par)))
            for k, err in zip(self.error_pe, errores):
                self.error_pe[k] = max(self.error_pe[k], float(err))


class Picos:
    def __init__(self, objetos, metricas=METRICAS):
        self.metricas = metricas
        self.valores = {regimen: np.full((3, objetos), -1.) for regimen in REGIMENES}
        self.indice = {regimen: np.full((3, objetos), -1, dtype=int) for regimen in REGIMENES}
        self.vector = {regimen: np.zeros((3, objetos, 3)) for regimen in REGIMENES}

    def agregar(self, regimen, estado, respuesta):
        respuesta = np.asarray(respuesta)
        magnitud = np.linalg.norm(respuesta, axis=-1)
        pico = self.valores[regimen]
        hay_maximo = magnitud-pico > 1e-12*np.maximum(1., pico)
        pico[hay_maximo] = magnitud[hay_maximo]
        self.indice[regimen][hay_maximo] = estado
        self.vector[regimen][hay_maximo] = respuesta[hay_maximo]

    def filas(self, nombre, indice, estados):
        for regimen, valores in self.valores.items():
            for j, metrica in enumerate(self.metricas):
                numero = int(self.indice[regimen][j, indice])
                estado = estados[numero]
                valor = valores[j, indice]
                vector = self.vector[regimen][j, indice]
                yield [nombre, regimen, metrica, valor, *vector, numero+1, estado.caso, estado.t_s]


def ejecutar(salida, destino, impacto=None, orugas=None):
    ver = leer_json(salida / "verificacion_r07.json")
    config = leer_json(salida / "configuracion_cad.json")
    os.environ["AETHER_CONFIG_CAD"] = str(salida / "configuracion_cad.json")
    origen = leer_json(destino / "propiedades_posiciones_r07.json")
    datos = leer_json(salida / "propiedades_r07.json")
    assert ver["sha256_cad"] == origen["sha256_cad"] == huella(salida / "AETHER-R07.FCStd")
    assert origen["sha256_bom"] == huella(salida / "bom_r07.csv")
    assert len(origen["posiciones"]) == datos["partes"]
    assert sum(p["solidos"] for p in origen["posiciones"]) == datos["solidos"]
    inventario = Inventario(origen["posiciones"], datos)
    if impacto and leer_json(impacto / "resumen_simscape_impacto_r07.json")["sha256_CAD"] != origen["sha256_cad"]:
        raise ValueError("La simulación de impacto corresponde a otro CAD.")
    estados = list(armar_estados(salida, config, leer_json(salida / "mision_r07.json"), impacto, orugas))
    cnt = Counter()
    validados = 0
    for numero, estado in enumerate(estados):
        cnt[(estado.regimen, estado.caso)] += 1
        validar = Path(estado.archivo).parent == Path(".") and estado.archivo not in {
            "casos_transporte_r07.csv", "referencia_transito_r07.csv"} and numero % 23 == 0
        inventario.resolver(estado, numero, datos, validar=validar)
        validados += validar
    assert max(inventario.error_pe.values()) < 1e-9
    cabecera = ["id", "regimen", "magnitud", "maximo", "componente_x", "componente_y",
                "componente_z", "estado_critico", "caso", "t_s"]
    picos = inventario.picos_piezas
    escribir_csv(destino / "maximos_posiciones_r07.csv", [*cabecera, "grupo", "pieza", "material", "plano"],
                 ([*fila, p["grupo"], p["componente"], p["material"], p["plano"]]
                  for i, p in enumerate(inventario.pos)
                  for fila in picos.filas(p["id"], i, estados)))
    for nombre, posiciones, picos in (("grupos", inventario.grupos, inventario.picos_grupos),
                                       ("totales", ["AETHER-M07-R07"], inventario.picos_total),
                                       ("juntas", [f"J{i}" for i in range(1, 7)], inventario.picos_juntas)):
        escribir_csv(destino / f"maximos_{nombre}_r07.csv", cabecera,
                     (fila for i, p in enumerate(posiciones) for fila in picos.filas(p, i, estados)))
    escribir_csv(destino / "casos_inventario_r07.csv",
                 ["estado", "regimen", "caso", "archivo", "fila", "t_s", "masa_carga_kg", "apoyos_desplegados",
                  "impacto_sin_portacarga",
                  "cabeceo_rad", "balanceo_rad", "ax_base_m_s2", "ay_base_m_s2", "az_base_m_s2", "omega_base_rad_s",
                  "alfa_base_rad_s2", *(f"q{i}_rad" for i in range(1, 7)),
                  *(f"qd{i}_rad_s" for i in range(1, 7)), *(f"qdd{i}_rad_s2" for i in range(1, 7))],
                 ([i+1, e.regimen, e.caso, e.archivo, e.fila, e.t_s, e.carga, int(e.apoyos), int(e.impacto),
                   *e.inclinacion, *e.aceleracion_base, e.omega_z, e.alfa_z, *e.q, *e.qd, *e.qdd]
                  for i, e in enumerate(estados)))
    casos = dict(Counter(e.regimen for e in estados))
    casos_impacto = sum(e.impacto for e in estados)
    posiciones_portacarga = int(inventario.cargas.sum())
    resumen = dict(revision=origen["revision"], sha256_cad=origen["sha256_cad"], sha256_bom=origen["sha256_bom"],
                   posiciones=datos["partes"], solidos=datos["solidos"], grupos=len(inventario.grupos),
                   masa_kg=float(inventario.masas.sum()), estados=len(estados), estados_por_regimen=casos,
                   archivos_entrada_sha256={n: huella(salida / n) for n in
                                           sorted({e.archivo for e in estados})},
                   evaluaciones_posicion=datos["partes"]*len(estados)-casos_impacto*posiciones_portacarga,
                   estados_impacto=casos_impacto, posiciones_portacarga=posiciones_portacarga,
                   estados_reducidos_orugas=sum(e.archivo.startswith(str(orugas.relative_to(salida))) for e in estados)
                   if orugas else 0,
                   estados_por_caso=[dict(regimen=r, caso=c, estados=n) for (r, c), n in cnt.items()],
                   errores_propiedades=inventario.error_propiedades,
                   cotejos_newton_euler=validados, errores_newton_euler=inventario.error_pe,
                   picos_totales=list(inventario.picos_total.filas("AETHER-M07-R07", 0, estados)),
                   alcance=("Peso y demanda inercial de masa propia por posición. Bastidor, orugas y mecanismos internos "
                            "se mueven con su cuerpo principal. En las trayectorias de Simscape se aplica el anclaje del "
                            "URDF. Los casos de sobrecarga representan la configuración de apoyos de mesa. "
                            "Las posiciones del portacarga con acople elástico durante el impacto y las reacciones "
                            "transmitidas por contacto se evalúan en el ensayo de impacto, fuera de este inventario. "
                            "La tabla no distribuye carga entre tornillos, contactos ni dientes de engranaje."))
    (destino / "resumen_inventario_r07.json").write_text(json.dumps(resumen, ensure_ascii=False, indent=2)+"\n",
                                                       encoding="utf-8")
    print(f"{resumen['posiciones']} posiciones, {resumen['grupos']} grupos, {resumen['estados']} estados.")
    print(f"{resumen['evaluaciones_posicion']} evaluaciones. Cierre Newton-Euler: {inventario.error_pe}.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida", type=Path)
    parser.add_argument("destino", type=Path)
    parser.add_argument("--impacto", type=Path)
    parser.add_argument("--orugas", type=Path)
    args = parser.parse_args()
    ejecutar(args.salida.resolve(), args.destino.resolve(),
             args.impacto.resolve() if args.impacto else None, args.orugas.resolve() if args.orugas else None)
