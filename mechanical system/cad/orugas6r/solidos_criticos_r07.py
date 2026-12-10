"""Comprueba perfiles sólidos R07 con cargas de casos críticos de la misión.

Convención de CalculiX: N, mm, MPa, s, tonelada. Salidas y registros de
movimiento en SI salvo las magnitudes indicadas expresamente en cada nombre.
"""

import argparse
import csv
from dataclasses import dataclass
from functools import cached_property
from hashlib import file_digest
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
from tempfile import NamedTemporaryFile
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from cad.fase7.fem import E, NU, LIMITE, mallar, cargar_cara, leer_resultados, von_mises
from cad.orugas6r.esfuerzos_r07 import seccion


MATERIAL_DENSIDAD = 2700.
GRAVEDAD = np.array([0., 0., 9.80665])
PERFILES = {
    # grupo rígido 0–5 de la pieza, junta distal, eje libre de la sección
    "AR10": (1, 2, 0),
    "AR16": (2, 3, 0),
    "SU03": (None, 0, 2),
    "CH11": (None, 0, 1),
}


@dataclass
class Perfil:
    codigo: str
    geometria: dict
    grupo: int | None
    junta: int
    eje: int

    @property
    def centro(self):
        return np.mean([self.geometria["min_mm"], self.geometria["max_mm"]], axis=0)

    @property
    def plano(self):
        return self.centro[self.eje] if self.codigo == "CH11" else self.geometria["max_mm"][self.eje]

    @property
    def centro_carga(self):
        punto = self.centro.copy()
        punto[self.eje] = self.plano
        return punto

    @property
    def masa(self):
        return MATERIAL_DENSIDAD*self.geometria["volumen_mm3"]*1e-9

    @property
    def longitud(self):
        return self.geometria["max_mm"][self.eje]-self.geometria["min_mm"][self.eje]

    @cached_property
    def secciones(self):
        return tuple(seccion(self.geometria,self.eje,i) for i in ((self.eje+1)%3,(self.eje+2)%3))


def leer(carpeta, nombre):
    return json.loads((carpeta / nombre).read_text(encoding="utf-8"))


def huella(ruta):
    with ruta.open("rb") as f:
        return file_digest(f, "sha256").hexdigest()


def tabla(ruta):
    return np.genfromtxt(ruta, delimiter=",", names=True, encoding="utf-8")


def cinem(local, perfil, puntos, R):
    if perfil.grupo is None:
        return local/1000, np.eye(3)
    return puntos[perfil.grupo]+R[perfil.grupo]@(local/1000), R[perfil.grupo]


def torsor_perfil(perfil, q, qd, qdd, datos, g, datos_juntas=None):
    """Resultante de los sólidos distales sobre la sección y aceleración propia."""
    from cad.orugas6r.simulacion import cadena, newton_euler, jacobiano_punto

    apoyos, rot, ejes = cadena(q, datos)
    if datos_juntas is None:
        fuerzas = np.empty((6, 3))
        momentos = np.empty((6, 3))
        newton_euler(q, qd, qdd, datos, reacciones=fuerzas, momentos=momentos, gravedad=g)
        fuerzas, momentos = -fuerzas, -momentos
    else:
        fuerzas, momentos = datos_juntas
    punto, R = cinem(perfil.centro_carga, perfil, apoyos, rot)
    j = perfil.junta
    F = fuerzas[j].copy()
    M = momentos[j] + np.cross(apoyos[j]-punto, F)
    # La carga de la torre incluye su propio peso antes de transmitirse al travesaño.
    if perfil.codigo == "CH11":
        su = datos["torre"]
        peso_torre = -su.masa*g
        F += peso_torre
        M += np.cross(su.centro/1000-punto, peso_torre)
    a = -g.copy()
    if perfil.grupo is not None:
        centro, _ = cinem(perfil.centro, perfil, apoyos, rot)
        J = jacobiano_punto(centro, apoyos, ejes, perfil.grupo)[:3]
        a -= J@qdd
        h = 1e-5
        if np.any(qd):
            jacobianos = []
            for extremo in (q+h*qd, q-h*qd):
                op, ro, ep = cadena(extremo, datos)
                cg, _ = cinem(perfil.centro, perfil, op, ro)
                jacobianos.append(jacobiano_punto(cg, op, ep, perfil.grupo)[:3])
            a -= (jacobianos[0]-jacobianos[1])@qd/(2*h)
    return np.r_[R.T@F, R.T@M*1000], R.T@a


def indicador(perfil, torsor, a):
    """Ranking de sección nominal; no representa el pico local de la malla."""
    e = perfil.eje
    v, w = (e+1)%3, (e+2)%3
    A, B = perfil.secciones
    F, M = torsor[...,:3], torsor[...,3:].copy()
    peso = perfil.masa*a
    brazo = np.eye(3)[e] * perfil.longitud
    if perfil.codigo != "CH11":
        M += np.cross(brazo, F) + np.cross(brazo/2, peso)
        N = F[...,e]+peso[...,e]
    else:
        M += np.cross(brazo/4, F+peso/2)
        M /= 2
        N = (F[...,e]+peso[...,e])/2
    normal = abs(N)/A["A_mm2"] + abs(M[...,v])/B["Z_mm3"] + abs(M[...,w])/A["Z_mm3"]
    torsion = abs(M[...,e])/(2*(A["b_mm"]-A["t_mm"])*(A["h_mm"]-A["t_mm"])*A["t_mm"])
    return np.hypot(normal, math.sqrt(3)*torsion)


def datos_casos(origen, perfiles, datos):
    from cad.orugas6r.simulacion import newton_euler

    puntos = {p.codigo: {"estatica": None, "inercia": None, "impacto": None} for p in perfiles}
    entradas = leer(origen, "entradas_corte_r07.json")
    poses_corte = {c["id"]: c for c in entradas["configuracion"]}
    cero = np.zeros(6)
    n_estaticas = n_inerciales = 0
    for nombre in ("control_nominal", "control_orientacion", "control_par_externo_j2"):
        serie = tabla(origen / f"{nombre}_r07.csv")
        for muestra in serie:
            q, qd, qdd = (np.array([muestra[patron % j] for j in range(1, 7)]) for patron in
                           ("q%d_rad", "qd%d_rad_s", "qdd%d_rad_s2"))
            for tipo, v, a in (("estatica", cero, cero), ("inercia", qd, qdd)):
                fuerzas = np.empty((6,3))
                momentos = np.empty((6,3))
                newton_euler(q,v,a,datos,reacciones=fuerzas,momentos=momentos)
                for perfil in perfiles:
                    actualizar(puntos[perfil.codigo],perfil,tipo,nombre,muestra["t_s"],q,v,a,datos,
                               GRAVEDAD,(-fuerzas,-momentos))
            n_estaticas += 1
            n_inerciales += 1
    for id_, caso in poses_corte.items():
        if caso["preaplicado"]:
            for perfil in perfiles:
                actualizar(puntos[perfil.codigo], perfil, "estatica", id_, 0., np.asarray(caso["q_rad"]),
                           cero, cero, datos, -np.asarray(caso["gravedad_equivalente_m_s2"])
                           if np.asarray(caso["gravedad_equivalente_m_s2"])[2] < 0
                           else np.asarray(caso["gravedad_equivalente_m_s2"]))
            n_estaticas += 1
    historias = {}
    rutas_impacto = sorted((origen/"simulaciones_criticas"/"impacto").glob("impacto_*_r07.csv"))
    if len(rutas_impacto) != len(list(origen.glob("impacto_*_r07.csv"))):
        rutas_impacto = sorted(origen.glob("impacto_*_r07.csv"))
    for ruta in rutas_impacto:
        if "referencia_sin_impacto" in ruta.name:
            continue
        id_ = next(k for k in poses_corte if ruta.name.startswith(f"impacto_{k}_"))
        q = np.asarray(poses_corte[id_]["q_rad"])
        g = np.asarray(poses_corte[id_]["gravedad_equivalente_m_s2"])
        if g[2] < 0:
            g = -g
        tiempos, posturas, historias_caso = torsor_impacto(ruta, perfiles, q, datos, g)
        historias[ruta.stem] = tiempos, historias_caso
        hash_traza = huella(ruta)
        for perfil in perfiles:
            torsor, a = historias_caso[perfil.codigo]
            k = int(np.argmax(indicador(perfil,torsor,a)))
            guardar_candidato(puntos[perfil.codigo],perfil,"impacto",ruta.stem,tiempos[k],
                             posturas[k],torsor[k],a[k])
            elegido = puntos[perfil.codigo]["impacto"]
            if elegido["caso"] == ruta.stem:
                elegido["sha256_traza"] = hash_traza
    conteos = {"estatica": n_estaticas, "inercia": n_inerciales,
               "impacto": sum(len(t) for t, _ in historias.values()), "trazas_impacto": len(historias)}
    return puntos, historias, conteos


def guardar_candidato(puntos, perfil, tipo, nombre, t, q, torsor, a):
    sigma = indicador(perfil, torsor, a)
    anterior = puntos[tipo]
    if anterior is None or sigma > anterior["indicador_MPa"]:
        puntos[tipo] = dict(caso=nombre, t_s=float(t), q_rad=np.asarray(q).tolist(),
                            F_N=torsor[:3].tolist(), M_Nm=(torsor[3:]/1000).tolist(),
                            aceleracion_propia_m_s2=a.tolist(), indicador_MPa=sigma)


def actualizar(puntos, perfil, tipo, nombre, t, q, qd, qdd, datos, g, juntas=None):
    torsor, ap = torsor_perfil(perfil, q, qd, qdd, datos, g, juntas)
    guardar_candidato(puntos, perfil, tipo, nombre, t, q, torsor, ap)


def torsor_impacto(ruta, perfiles, q, datos, g):
    from cad.orugas6r.simulacion import cadena, newton_euler

    serie = tabla(ruta)
    if "J1_Fx_N" in serie.dtype.names and "q1_rad" in serie.dtype.names:
        posturas = np.column_stack([serie[f"q{i}_rad"] for i in range(1,7)])
        P, r = cadena_lote(posturas,datos)
        resultado = {}
        for perfil in perfiles:
            j = perfil.junta
            A = r[:,perfil.grupo] if perfil.grupo is not None else np.broadcast_to(np.eye(3),(len(serie),3,3))
            origen_perfil = P[:,perfil.grupo] if perfil.grupo is not None else np.zeros((len(serie),3))
            centro = origen_perfil + A@(perfil.centro_carga/1000)
            Rji = r[:,j]@datos["marcos_juntas"][j]
            F = (Rji@np.column_stack([serie[f"J{j+1}_F{e}_N"] for e in "xyz"])[...,None])[...,0]
            M = (Rji@np.column_stack([serie[f"J{j+1}_M{e}_Nm"] for e in "xyz"])[...,None])[...,0]
            M += np.cross(P[:,j]-centro,F)
            if perfil.codigo == "CH11":
                su = datos["torre"]
                peso = -su.masa*g
                F += peso
                M += np.cross(su.centro/1000-centro,peso)
            AT = A.transpose(0,2,1)
            resultado[perfil.codigo] = np.column_stack([(AT@F[...,None])[...,0],
                       1000*(AT@M[...,None])[...,0]]), -(AT@g)
        return serie["t_s"],posturas,resultado
    p, R, _ = cadena(q, datos)
    transformacion = R[5] @ datos["marcos_juntas"][5]
    # smimport apila una transformación de eje. El verificador del SLX
    # comprueba que el +Z de la junta coincide con el +X de la brida.
    Fx = np.column_stack([serie[f"J6_F{e}_N"] for e in "xyz"]) @ transformacion.T
    Mx = np.column_stack([serie[f"J6_M{e}_Nm"] for e in "xyz"]) @ transformacion.T
    # Se conserva la carga estática de los cuerpos anteriores a J6, y la
    # reacción de los cuerpos posteriores procede de la medición.
    f = np.empty((6,3))
    m = np.empty((6,3))
    newton_euler(q, np.zeros(6), np.zeros(6), datos, reacciones=f, momentos=m, gravedad=g)
    resultado = {}
    for perfil in perfiles:
        j = perfil.junta
        centro, A = cinem(perfil.centro_carga, perfil, p, R)
        F = -f[j]+f[5]+Fx
        M = -m[j]+m[5]+np.cross(p[5]-p[j], f[5])+Mx+np.cross(p[5]-p[j], Fx)
        M += np.cross(p[j]-centro, F)
        if perfil.codigo == "CH11":
            su = datos["torre"]
            peso = -su.masa*g
            F += peso
            M += np.cross(su.centro/1000-centro, peso)
        resultado[perfil.codigo] = np.column_stack([F@A, 1000*M@A]), np.broadcast_to(-A.T@g,(len(serie),3))
    return serie["t_s"],np.broadcast_to(q,(len(serie),6)),resultado


def cadena_lote(posturas,datos):
    n = len(posturas)
    P = np.zeros((n,6,3))
    R = np.zeros((n,6,3,3))
    p = np.zeros((n,3))
    r = np.broadcast_to(np.eye(3),(n,3,3))
    for i,j in enumerate(datos["juntas"]):
        p = p + r@j["desplazamiento_m"]
        r = r @ Rotation.from_rotvec(posturas[:,i,None]*np.asarray(j["eje"])).as_matrix()
        P[:,i], R[:,i] = p,r
    return P,R


def verificar_marcos_impacto(origen):
    from xml.etree import ElementTree as ET

    with ZipFile(origen / "urdf" / "aether_impacto_urdf_r07.slx") as z:
        urdf = ET.parse(origen / "urdf" / "aether_r07.urdf")
        marcos = {}
        for nombre in z.namelist():
            if not re.fullmatch(r"simulink/systems/system_\d+\.xml", nombre):
                continue
            root = ET.fromstring(z.read(nombre))
            for i in range(1,7):
                elem = root.find(f"Block[@Name='j{i}_AxisInvTransform']/InstanceData")
                if elem is None:
                    continue
                # B de AxisInvTransform es la brida y F el seguidor.
                eje = np.fromstring(elem.findtext("P[@Name='RotationArbitraryAxis']").strip("[]").replace(",", " "),
                                    sep=" ")
                angulo = float(elem.findtext("P[@Name='RotationAngle']"))
                # Se comprueba la convención explícita mediante el eje URDF.
                urdf_eje = np.fromstring(urdf.find(f"joint[@name='j{i}']/axis").get("xyz"), sep=" ")
                R = Rotation.from_rotvec(eje*angulo).as_matrix()
                np.testing.assert_allclose(R[:,2], urdf_eje, atol=1e-12)
                marcos[i-1] = R
    if len(marcos) != 6:
        raise ValueError("No se encontraron los seis marcos de medición en Simscape")
    return np.array([marcos[i] for i in range(6)])


def bases_nodales(perfil, nodos, elems):
    e = perfil.eje
    v, w = (e+1)%3, (e+2)%3
    fuerza = cargar_cara(nodos, elems, e, v, perfil.plano, 1., 0.)
    bases = np.zeros((len(fuerza), 3, 6))
    indices = sorted(fuerza)
    for i, n in enumerate(indices):
        bases[i,:,:3] = fuerza[n][0]*np.eye(3)
    f2 = cargar_cara(nodos, elems, e, v, perfil.plano, 0., 1.)
    f3 = cargar_cara(nodos, elems, e, w, perfil.plano, 0., 1.)
    # Si r está en el plano, t(r)=omega cruz r. Sus dos momentos
    # de área se obtienen reutilizando la integración cuadrática de la cara.
    vi = seccion(perfil.geometria, e, v)["I_mm4"]
    wi = seccion(perfil.geometria, e, w)["I_mm4"]
    vectores = np.eye(3)
    for i,n in enumerate(indices):
        r = f2[n][1]*vi*vectores[v]+f3[n][1]*wi*vectores[w]
        for j, I in ((e,vi+wi), (v,wi), (w,vi)):
            bases[i,:,3+j] = np.cross(vectores[j],r)/I
    coords = np.array([nodos[n] for n in indices])-perfil.centro_carga
    np.testing.assert_allclose(bases.sum(axis=0), np.eye(6)[:3], atol=2e-10)
    momentos = np.cross(coords[:,:,None], bases, axis=1).sum(axis=0)
    np.testing.assert_allclose(momentos, np.eye(6)[3:], atol=2e-10)
    return indices, bases


def escribir_nset(f, nombre, grupo):
    f.write(f"*NSET, NSET={nombre}\n")
    for i in range(0,len(grupo),12):
        f.write(",".join(map(str,grupo[i:i+12]))+"\n")


def escribir_modelo(f, perfil, nodos, elems, fijos, carga):
    f.write("*HEADING\nAETHER R07 " + perfil.codigo + "\n*NODE\n")
    for n,p in nodos.items():
        f.write(",".join([str(n),*map(str,p)])+"\n")
    f.write("*ELEMENT,TYPE=C3D20R,ELSET=PERFIL\n")
    for n,p in elems.items():
        f.write(",".join(map(str,[n,*p[:14]]))+",\n"+",".join(map(str,p[14:]))+"\n")
    escribir_nset(f, "APOYO", fijos)
    escribir_nset(f, "CARGA", carga)
    f.write(f"*MATERIAL,NAME=AL6061T6\n*ELASTIC\n{E},{NU}\n*DENSITY\n{MATERIAL_DENSIDAD*1e-12:.12g}\n")
    f.write("*SOLID SECTION,ELSET=PERFIL,MATERIAL=AL6061T6\n*BOUNDARY\nAPOYO,1,3,0\n")


def apoyos(perfil, nodos):
    e = perfil.eje
    a,b = perfil.geometria["min_mm"][e],perfil.geometria["max_mm"][e]
    return [n for n,co in nodos.items() if abs(co[e]-a)<1e-7 or
            (perfil.codigo == "CH11" and abs(co[e]-b)<1e-7)]


def ejecutar_ccx(ccx, carpeta):
    with (carpeta/"calculix.log").open("w") as f:
        r = subprocess.run([str(ccx), "-i", "caso"], cwd=carpeta,
                           env={**os.environ,"OMP_NUM_THREADS":"1","CCX_NPROC_STIFFNESS":"1"},
                           stdout=f, stderr=subprocess.STDOUT, check=False)
    informe = (carpeta/"calculix.log").read_text(encoding="utf-8", errors="replace")
    if r.returncode or "*ERROR" in informe or "Job finished" not in informe:
        raise ValueError(f"CalculiX {carpeta}: {informe[-2200:]}")


def datos_candidato(caso):
    return np.r_[caso["F_N"], np.array(caso["M_Nm"])*1000], np.array(caso["aceleracion_propia_m_s2"])


def resolver_estatico(ccx, carpeta, perfil, h, caso):
    carpeta.mkdir(parents=True, exist_ok=True)
    nodos, elems = mallar(perfil.geometria, perfil.eje, h, centro=perfil.codigo=="CH11")
    ids, bases = bases_nodales(perfil, nodos, elems)
    fijos = apoyos(perfil, nodos)
    torsor, g = datos_candidato(caso)
    carga = bases@torsor
    peso = perfil.masa*g
    with (carpeta/"caso.inp").open("w") as f:
        escribir_modelo(f, perfil, nodos, elems, fijos, ids)
        f.write("*STEP\n*STATIC\n*CLOAD\n")
        for n, vals in zip(ids,carga):
            for i,v in enumerate(vals,1):
                if abs(v)>1e-12:
                    f.write(f"{n},{i},{v:.12g}\n")
        if np.any(g):
            magnitud = float(np.linalg.norm(g))
            # Densidad en t/mm³ y aceleración de cuerpo en mm/s².
            f.write(f"*DLOAD\nPERFIL,GRAV,{magnitud*1000:.12g},"+
                    ",".join(f"{x/magnitud:.12g}" for x in g)+"\n")
        f.write("*NODE PRINT,NSET=CARGA\nU\n*NODE PRINT,NSET=APOYO\nRF\n")
        f.write("*EL PRINT,ELSET=PERFIL\nS\n*END STEP\n")
    ejecutar_ccx(ccx, carpeta)
    dat = (carpeta/"caso.dat")
    r = leer_resultados(dat)
    np.testing.assert_equal(len(set(r["u"]).intersection(ids)),len(ids))
    xyz = np.array([nodos[n] for n in fijos])-perfil.centro_carga
    reac = extraer_reacciones(dat)
    reactiva = np.array([reac[n] for n in fijos])
    # RF de CalculiX incluye la parte de las cargas externas en el nodo
    # de apoyo. Se retira la carga volumétrica consistente de los C3D20R.
    indices = {n: i for i,n in enumerate(fijos)}
    for el in elems.values():
        interseccion = [(i,indices[n]) for i,n in enumerate(el) if n in indices]
        if not interseccion:
            continue
        volumen = np.prod(np.ptp([nodos[n] for n in el[:8]],axis=0))
        fraccion = volumen/perfil.geometria["volumen_mm3"]
        for i,posicion in interseccion:
            reactiva[posicion] -= peso*fraccion*(-1/8 if i<8 else 1/6)
    residuo_F = np.linalg.norm(reactiva.sum(axis=0)+torsor[:3]+peso)
    residuo_M = np.linalg.norm(np.cross(xyz, reactiva).sum(axis=0)+torsor[3:] +
                               np.cross(perfil.centro-perfil.centro_carga,peso))
    if residuo_F>2e-3 or residuo_M>1.:
        raise ValueError(f"Equilibrio de {perfil.codigo}: {residuo_F} N, {residuo_M} N mm")
    centroides = {i: float(np.mean([nodos[n][perfil.eje] for n in el[:8]]))
                  for i,el in elems.items()}
    xmin = perfil.geometria["min_mm"][perfil.eje]
    transversal = np.array(perfil.geometria["max_mm"])-perfil.geometria["min_mm"]
    franja = min(max(np.delete(transversal,perfil.eje)),perfil.longitud*.24)
    interior = {i for i,x in centroides.items() if min(abs(x-xmin),abs(x-perfil.plano)) >= franja
                and (perfil.codigo!="CH11" or abs(x-perfil.geometria["max_mm"][perfil.eje])>=franja)}
    maximos = {}
    puntos = []
    for e, sigma in r["s"]:
        valor = von_mises(sigma)
        x = round(centroides[e]-xmin,9)
        maximos[x] = max(valor,maximos.get(x,0.))
        if e in interior:
            puntos.append((valor,e))
    sigma_max = max(maximos.values())
    sigma_int, e_critico = max(puntos or [(von_mises(s),e) for e,s in r["s"]])
    with (carpeta/"tension_axial.csv").open("w", newline="") as f:
        salida=csv.writer(f)
        salida.writerow(["posicion_mm","von_mises_MPa"])
        salida.writerows(sorted(maximos.items()))
    d = np.array([r["u"][i] for i in ids])
    return dict(h_mm=h, nodos=len(nodos), elementos=len(elems), sigma_max_MPa=sigma_max,
                sigma_interior_MPa=sigma_int, elemento_interior=e_critico,
                desplazamiento_medio_mm=float(np.linalg.norm(np.mean(d,axis=0))),
                desplazamiento_maximo_mm=float(np.linalg.norm(d,axis=1).max()),
                equilibrio_N=float(residuo_F), equilibrio_Nm=float(residuo_M/1000),
                archivo_tension=str((carpeta/"tension_axial.csv").relative_to(carpeta.parents[2])))


def extraer_reacciones(ruta):
    activado = False
    resultado = {}
    for linea in ruta.read_text().splitlines():
        if "forces" in linea and "APOYO" in linea:
            activado = True
        elif linea.strip() and activado:
            partes = linea.split()
            if len(partes)==4 and partes[0].isdigit():
                resultado[int(partes[0])] = list(map(float,partes[1:]))
            else:
                break
    return resultado


def escribir_amplitud(f,nombre,t,valores):
    f.write(f"*AMPLITUDE,NAME={nombre}\n")
    pares = [f"{x:.9g},{v:.11g}" for x,v in zip(t,valores)]
    for i in range(0,len(t),4):
        f.write(",".join(pares[i:i+4])+"\n")


def resolver_transitorio(ccx,carpeta,perfil,h,caso,historia,modos=16,dt=0.000125):
    """Respuesta modal del sólido a la historia de carga transportada a su sección."""
    carpeta.mkdir(parents=True,exist_ok=True)
    nodos,elems=mallar(perfil.geometria,perfil.eje,h,centro=perfil.codigo=="CH11")
    ids,bases=bases_nodales(perfil,nodos,elems)
    fijos=apoyos(perfil,nodos)
    tiempos,componentes=historia
    fuerzas,_=componentes[perfil.codigo]
    t_pico = caso["t_s"]
    t_fuerza = tiempos[int(np.argmax(np.linalg.norm(fuerzas[:,:3],axis=1)))]
    inicio = max(tiempos[0], min(t_pico,t_fuerza)-.02)
    final = min(tiempos[-1],t_pico+.022)
    rampa = .025
    t_pre = np.arange(round(rampa/dt))*dt
    t_carga = inicio + np.arange(int(np.ceil((final-inicio)/dt))+1)*dt
    t = np.r_[t_pre,rampa+t_carga-inicio]
    cin = np.column_stack([np.interp(t_carga,tiempos,v) for v in fuerzas.T])
    factor = (1-np.cos(np.pi*t_pre/rampa))/2
    historia_torsor = np.concatenate([factor[:,None]*cin[0],cin])
    cargas = np.einsum("ndc,tc->ndt",bases,historia_torsor)
    no_nulas = np.argwhere(np.max(abs(cargas),axis=2)>1e-10)
    if not len(no_nulas):
        raise ValueError(f"No se encontró excitación de {perfil.codigo} durante el corte")
    elementos_objetivo = caso["mallas"][0]["elemento_interior"]
    with (carpeta/"caso.inp").open("w") as f:
        escribir_modelo(f,perfil,nodos,elems,fijos,ids)
        f.write(f"*ELSET,ELSET=CRITICO\n{elementos_objetivo}\n")
        for k,(i,d) in enumerate(no_nulas,1):
            escribir_amplitud(f,f"FUERZA{k}",t,cargas[i,d])
        f.write(f"*STEP\n*FREQUENCY,STORAGE=YES\n{modos}\n*CLOAD\n")
        for i,d in no_nulas:
            f.write(f"{ids[i]},{d+1},0.\n")
        f.write(f"*END STEP\n*STEP,INC={len(t)+10}\n*MODAL DYNAMIC\n{dt:.9g},{t[-1]:.9g}\n")
        f.write(f"*MODAL DAMPING\n1,{modos},0.02\n")
        for k,(i,d) in enumerate(no_nulas,1):
            f.write(f"*CLOAD,AMPLITUDE=FUERZA{k}\n{ids[i]},{d+1},1.\n")
        f.write("*NODE PRINT,NSET=CARGA\nU\n*EL PRINT,ELSET=CRITICO\nS\n*END STEP\n")
    ejecutar_ccx(ccx,carpeta)
    serie = leer_serie_modal(carpeta/"caso.dat")
    resp = []
    for t_sim,d,s in serie:
        t_fis = inicio+t_sim-rampa
        if t_fis < inicio-dt/2 or t_fis > final+dt/2:
            continue
        u_medio = np.mean(d,axis=0)
        resp.append([t_fis,*u_medio,float(np.linalg.norm(u_medio)),max(von_mises(v) for v in s)])
    np.testing.assert_array_less(2,len(resp))
    arch = carpeta/"respuesta.csv"
    with arch.open("w",newline="") as f:
        salida=csv.writer(f)
        salida.writerow(["t_s","ux_mm","uy_mm","uz_mm","u_mm","sigma_MPa"])
        salida.writerows(resp)
    arr = np.array(resp)
    i_dt,i_st = (int(np.argmax(arr[:,i])) for i in (4,5))
    resp_max = lambda i,k: dict(t_s=arr[i,0],valor=arr[i,k])
    return dict(h_mm=h,modos=modos,paso_s=dt,amortiguamiento_modal=0.02,
                frecuencias_Hz=frecuencias_modal(carpeta/"caso.dat",modos),
                apoyo="empotramiento bilateral" if perfil.codigo=="CH11" else "empotramiento proximal",
                carga_aplicada="torsor frontal variable de Simscape; masa del sólido, sin peso propio local",
                t_inicio_s=inicio,t_final_s=final,rampa_previa_s=rampa,
                elemento_observado=elementos_objetivo,
                desplazamiento_max_mm=resp_max(i_dt,4),sigma_elemento_max_MPa=resp_max(i_st,5),
                archivo_respuesta=str(arch.relative_to(carpeta.parents[2])))


def frecuencias_modal(ruta,n):
    frecuencias = []
    activar = False
    for linea in ruta.read_text().splitlines():
        if "E I G E N V A L U E" in linea:
            activar = True
        elif "P A R T I C I P A T I O N" in linea:
            break
        elif activar:
            a = linea.split()
            if len(a)==5 and a[0].isdigit():
                frecuencias.append(float(a[3]))
    np.testing.assert_equal(len(frecuencias),n)
    return frecuencias


def leer_serie_modal(ruta):
    datos = {}
    tipo, t = None,None
    for linea in ruta.read_text().splitlines():
        if " for set " in linea and " and time " in linea:
            t = float(linea.split()[-1])
            tipo = "u" if "displacements" in linea and "CARGA" in linea else (
                   "s" if "stresses" in linea and "CRITICO" in linea else None)
        elif tipo is not None and linea.strip():
            c = linea.split()
            formato = (len(c)==4 if tipo=="u" else len(c)==8)
            if formato and c[0].isdigit():
                datos.setdefault(t,{"u":[],"s":[]})[tipo].append(list(map(float,c[1:] if tipo=="u" else c[2:])))
    return [(t,d["u"],d["s"]) for t,d in sorted(datos.items()) if d["u"] and d["s"]]


def simular_transitorios(origen,salida,ccx,perfiles,datos,informe,historias=None):
    if historias is None:
        casos = leer(origen,"entradas_corte_r07.json")["configuracion"]
        historias = {}
        nombres = {informe["perfiles"][p.codigo]["impacto"]["caso"] for p in perfiles}
        for nombre in nombres:
            e = next(c for c in casos if nombre.startswith("impacto_"+c["id"]+"_"))
            alternativas = (origen/"simulaciones_criticas"/"impacto"/f"{nombre}.csv",origen/f"{nombre}.csv")
            hashes = {informe["perfiles"][p.codigo]["impacto"].get("sha256_traza") for p in perfiles
                      if informe["perfiles"][p.codigo]["impacto"]["caso"] == nombre}
            ruta = next((p for p in alternativas if p.exists() and huella(p) in hashes),None)
            if ruta is None:
                raise ValueError(f"La traza crítica {nombre} cambió. Calcula primero las instantáneas.")
            t,_,hist = torsor_impacto(ruta,perfiles,np.asarray(e["q_rad"]),datos,np.asarray(e["gravedad_equivalente_m_s2"]))
            historias[nombre] = t,hist
    for p in perfiles:
        casos = informe["perfiles"][p.codigo]
        caso = casos["impacto"]
        historial = historias[caso["caso"]]
        h = caso["mallas"][0]["h_mm"]
        niveles = (("convencional",12,.000125),("refinado",18,.0000625),
                   ("fino",40 if p.codigo=="SU03" else 30,.00003125))
        if p.codigo in ("SU03","CH11"):
            niveles += (("modal_ampliado",80 if p.codigo=="SU03" else 64,.000015625),)
        existentes = {v["modos"]:v for v in casos.get("transitorio",{}).get("niveles",[])}
        r = [
            existentes[modos] if modos in existentes and existentes[modos]["paso_s"]==dt else
            resolver_transitorio(ccx,salida/p.codigo/"transitorio"/tag,p,h,caso,historial,modos,dt)
            for tag,modos,dt in niveles
        ]
        a,b = r[-2:]
        indicadores = ("desplazamiento_max_mm","sigma_elemento_max_MPa")
        variacion = {k:abs(b[k]["valor"]/a[k]["valor"]-1) for k in indicadores}
        casos["transitorio"] = dict(caso=caso["caso"],niveles=r,variacion_rel=variacion)
        print(p.codigo,"transitorio",*(b[k] for k in indicadores),variacion,flush=True)


def guardar_json(ruta,informe):
    with NamedTemporaryFile(mode="w",encoding="utf-8",dir=ruta.parent,delete=False) as f:
        json.dump(informe,f,ensure_ascii=False,indent=2)
        f.write("\n")
    Path(f.name).replace(ruta)


def ejecutar(origen, salida, ccx, piloto=False, solo_transitorio=False):
    salida.mkdir(parents=True, exist_ok=True)
    os.environ["AETHER_CONFIG_CAD"] = str(origen / "configuracion_cad.json")
    origenes = leer(origen, "perfiles_r07.json")
    if huella(origen/"AETHER-R07.FCStd") != origenes["sha256_cad"]:
        raise ValueError("Perfiles y archivo CAD pertenecen a revisiones distintas")
    datos = leer(origen,"propiedades_r07.json")
    if huella(origen/"propiedades_r07.json")!=leer(origen,"verificacion_r07.json")["sha256_propiedades"]:
        raise ValueError("Las propiedades del CAD no coinciden con la revisión verificada")
    perfiles = [Perfil(id_,origenes["secciones"][id_],*config) for id_,config in PERFILES.items()]
    datos["torre"] = next(p for p in perfiles if p.codigo=="SU03")
    datos["marcos_juntas"] = verificar_marcos_impacto(origen)
    ruta_informe = salida/"resumen_solidos_r07.json"
    if solo_transitorio:
        informe = leer(salida,ruta_informe.name)
        if informe["sha256_cad"] != origenes["sha256_cad"]:
            raise ValueError("Las instantáneas corresponden a otro CAD")
        simular_transitorios(origen,salida,ccx,perfiles,datos,informe)
        guardar_json(ruta_informe,informe)
        return
    puntos, historias, conteo = datos_casos(origen, perfiles, datos)
    seleccion = dict(sha256_cad=origenes["sha256_cad"],muestras=conteo,casos=puntos,
                     marcos_juntas_en_eslabon=datos["marcos_juntas"].tolist())
    guardar_json(salida/"seleccion_solidos_r07.json",seleccion)
    resultados = {}
    for perfil in perfiles[:1] if piloto else perfiles:
        casos = {}
        for tipo in ["estatica"] if piloto else puntos[perfil.codigo]:
            caso = puntos[perfil.codigo][tipo]
            mallas = []
            niveles = [12.] if piloto else ([12.,7.] if perfil.codigo=="SU03" else [10.,7.])
            for h in niveles:
                carpeta = salida/perfil.codigo/tipo/f"h_{h:g}"
                fem = resolver_estatico(ccx, carpeta, perfil, h, caso)
                mallas.append(fem)
                print(perfil.codigo,tipo,h,fem["sigma_interior_MPa"],fem["desplazamiento_medio_mm"],flush=True)
            detalle = dict(**caso,mallas=mallas)
            if len(mallas)>1:
                a,b = mallas
                detalle.update(cambio_desplazamiento_rel=abs(b["desplazamiento_medio_mm"]/a["desplazamiento_medio_mm"]-1),
                               cambio_sigma_interior_rel=abs(b["sigma_interior_MPa"]/a["sigma_interior_MPa"]-1))
            casos[tipo] = detalle
        resultados[perfil.codigo] = casos
    informe = dict(revision=datos["revision"], sha256_cad=origenes["sha256_cad"], muestras=conteo,
                   modulo_MPa=E, poisson=NU, fluencia_referencia_MPa=LIMITE, perfiles=resultados)
    guardar_json(ruta_informe,informe)
    if not piloto:
        simular_transitorios(origen,salida,ccx,perfiles,datos,informe,historias)
        guardar_json(ruta_informe,informe)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("origen",type=Path,nargs="?",default=ROOT/"build/retencion_r07")
    p.add_argument("--salida",type=Path)
    p.add_argument("--ccx",type=Path,required=True)
    p.add_argument("--piloto",action="store_true")
    p.add_argument("--solo-transitorio",action="store_true")
    a = p.parse_args()
    carpeta = a.origen.resolve()
    ejecutar(carpeta, a.salida or carpeta/"simulaciones_criticas"/"solidos", a.ccx.resolve(), a.piloto,
             a.solo_transitorio)
