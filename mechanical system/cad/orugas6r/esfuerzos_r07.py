"""Reacciones 6R y resistencia elástica de las secciones CAD de AETHER R07."""

import argparse
import csv
from hashlib import file_digest
import json
from math import hypot, pi, sqrt
import os
from pathlib import Path
import shutil
import sys

import numpy as np

RAIZ = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(RAIZ))
from cad.fase7.fem import E, LIMITE, NU, resolver


def leer(carpeta, nombre):
    return json.loads((carpeta / nombre).read_text(encoding="utf-8"))


def reacciones(carpeta, datos):
    from cad.orugas6r.simulacion import cadena, newton_euler

    tabla = np.genfromtxt(carpeta / "trayectoria_r07.csv", delimiter=",", names=True)
    fuerza = np.empty((len(tabla), 6, 3))
    momento = np.empty_like(fuerza)
    base = np.empty((len(tabla), 3))
    for i, muestra in enumerate(tabla):
        q, qd, qdd = ([muestra[patron % j] for j in range(1, 7)] for patron in
                      ("q%d_rad", "qd%d_rad_s", "qdd%d_rad_s2"))
        par, _, base[i] = newton_euler(q, qd, qdd, datos, reacciones=fuerza[i], momentos=momento[i])
        np.testing.assert_allclose(par, [muestra[f"tau{j}_Nm"] for j in range(1, 7)], atol=1e-9)
        np.testing.assert_allclose(np.sum(momento[i] * cadena(q, datos)[2], axis=1), par, atol=1e-10)
    f = np.linalg.norm(fuerza, axis=2)
    m = np.linalg.norm(momento, axis=2)
    with (carpeta / "reacciones_estructurales_r07.csv").open("w", newline="", encoding="utf-8") as archivo:
        salida = csv.writer(archivo)
        campos = [f"{magnitud}{i}{eje}_{unidad}" for magnitud, unidad in (("F", "N"), ("M", "Nm"))
                  for i in range(1, 7) for eje in "xyz"]
        salida.writerow(["t_s", *campos, *(f"F{i}_N" for i in range(1, 7)),
                         *(f"M{i}_Nm" for i in range(1, 7)), "M_Bx_Nm", "M_By_Nm", "M_Bz_Nm"])
        for i, t in enumerate(tabla["t_s"]):
            salida.writerow([t, *fuerza[i].ravel(), *momento[i].ravel(), *f[i], *m[i], *base[i]])
    return fuerza, f, m


def seccion(prisma, eje, flexion):
    dimensiones = np.subtract(prisma["max_mm"], prisma["min_mm"])
    l, h = dimensiones[[eje, flexion]]
    b = dimensiones[3-eje-flexion]
    t = prisma["pared_mm"]
    a = b*h-(b-2*t)*(h-2*t)
    i = (b*h**3-(b-2*t)*(h-2*t)**3)/12
    np.testing.assert_allclose(a*l, prisma["volumen_mm3"], rtol=1e-9)
    return dict(L_mm=l, b_mm=b, h_mm=h, t_mm=t, A_mm2=a, I_mm4=i, Z_mm3=i/(h/2))


def flexibilidad(carpeta, perfiles, datos):
    """Flecha vertical incremental del TCP debida al peso del portacarga."""
    from cad.orugas6r.simulacion import cadena

    nodos = np.genfromtxt(carpeta / "trayectoria_r07.csv", delimiter=",", names=True)
    gravedad = 9.80665
    carga = datos["cuerpos"]["Carga"]["masa"] * gravedad
    G = E/(2*(1+NU))
    fracciones = (1-1/sqrt(3))/2, (1+1/sqrt(3))/2
    soportes = []
    for codigo, i, eje in (("AR10", 1, 0), ("AR16", 2, 0), ("SU03", None, 2)):
        v, w = (eje+1) % 3, (eje+2) % 3
        p = perfiles[codigo]
        sec = seccion(p, eje, w)
        largo, b, h, t = (sec[k] for k in ("L_mm", "b_mm", "h_mm", "t_mm"))
        iv, iw = sec["I_mm4"], seccion(p, eje, v)["I_mm4"]
        jt = 2*t*((b-t)*(h-t))**2/((b-t)+(h-t))
        a = np.mean([p["min_mm"], p["max_mm"]], axis=0)
        muestras = np.tile(a, (2,1))
        muestras[:, eje] = p["min_mm"][eje]+largo*np.asarray(fracciones)
        soportes.append((i, (eje, v, w), muestras, largo, sec["A_mm2"], iv, iw, jt))
    sec = seccion(perfiles["CH11"], 1, 2)
    flecha_ch = carga*sec["L_mm"]**3/(48*E*sec["I_mm4"])
    resultados = []
    carga_b = np.array([0., 0., -carga])
    for fila in nodos:
        q = [fila[f"q{j}_rad"] for j in range(1,7)]
        tcp = 1000*np.array([fila[f"tcp_{eje}_m"] for eje in "xyz"])
        origenes, rotaciones, _ = cadena(q, datos)
        flechas = []
        for i, ejes, muestras, largo, area, iv, iw, jt in soportes:
            R = np.eye(3) if i is None else rotaciones[i]
            O = np.zeros(3) if i is None else 1000*origenes[i]
            centros = O + muestras @ R.T
            n_axial = (R.T @ carga_b)[ejes[0]]
            m = (np.cross(tcp-centros, carga_b) @ R)[:, ejes]
            densidad = n_axial**2/(E*area) + m[:,0]**2/(G*jt) + m[:,1]**2/(E*iv) + m[:,2]**2/(E*iw)
            flechas.append(float(np.mean(densidad)*largo/carga))
        resultados.append([float(fila["t_s"]), *flechas, flecha_ch, sum(flechas)+flecha_ch])
    maximo = max(resultados, key=lambda fila: fila[-1])
    with (carpeta / "flexibilidad_r07.csv").open("w",newline="",encoding="utf-8") as f:
        escritor = csv.writer(f)
        escritor.writerow(["t_s", "AR10_mm", "AR16_mm", "SU03_mm", "CH11_mm", "TCP_mm"])
        escritor.writerows(resultados)
    resumen = dict(carga_incremental_N=carga, muestra_maxima=maximo, muestra_deposito=resultados[-1],
                   muestras=len(resultados))
    (carpeta / "flexibilidad_r07.json").write_text(json.dumps(resumen, indent=2)+"\n", encoding="utf-8")


def comprobar(carpeta, ccx):
    os.environ["AETHER_CONFIG_CAD"] = str(carpeta / "configuracion_cad.json")
    datos = leer(carpeta, "propiedades_r07.json")
    perfiles = leer(carpeta, "perfiles_r07.json")
    verificacion = leer(carpeta, "verificacion_r07.json")
    with (carpeta / "AETHER-R07.FCStd").open("rb") as cad, (carpeta / "propiedades_r07.json").open("rb") as props:
        huella = file_digest(cad, "sha256").hexdigest()
        assert huella == verificacion["sha256_cad"] == perfiles["sha256_cad"]
        assert file_digest(props, "sha256").hexdigest() == verificacion["sha256_propiedades"]
    fuerza, f, m = reacciones(carpeta, datos)
    masa = leer(carpeta, "estiba_r07.json")["masa_con_carga_kg"]
    peso_movil = sum(datos["cuerpos"][b]["masa"] for b in
                     ("Giro", "Hombro", "Codo", "Rollo", "Inclinacion", "Brida", "Carga"))*9.80665
    exceso_vertical = max(0.0, float(fuerza[:, 0, 2].max()) - peso_movil)
    peso = masa * 9.80665
    factor = leer(carpeta, "configuracion_cad.json")["carga_r04"]["factor_fluencia"]
    perfiles_fem = {}
    for codigo, eje, flexion in (("AR10", 0, 2), ("AR16", 0, 2), ("SU03", 2, 0), ("CH11", 1, 2)):
        simple = codigo == "CH11"
        caso = dict(eje=eje, direccion=flexion, fuerza=-(peso+exceso_vertical if simple else 250.),
                    momento=0. if simple else 48000., signo_cupla=1, carga_consistente=True,
                    revision="AETHER-M07-R07", apoyo_simple=simple)
        prisma = perfiles["secciones"][codigo]
        dimensiones = seccion(prisma, eje, flexion)
        l, z = dimensiones["L_mm"], dimensiones["Z_mm3"]
        demanda = ((abs(caso["fuerza"])*l/4) if simple else (abs(caso["fuerza"])*l+caso["momento"])) / z
        niveles = (6., 4.5, 3.5) if codigo == "SU03" else (8., 5., 3.8)
        mallas = [resolver(codigo, h, carpeta, ccx, caso, prisma, exportar_tensiones=h == niveles[-1])
                  for h in niveles]
        fina = mallas[-1]
        variacion = abs(fina["flecha_fem_mm"]/mallas[-2]["flecha_fem_mm"] - 1)
        carpeta_fem = carpeta / "fem" / f"{codigo}-{niveles[-1]:.1f}".replace(".", "p")
        shutil.copyfile(carpeta_fem / "tension_axial.csv", carpeta / f"tension_axial_{codigo}_r07.csv")
        perfiles_fem[codigo] = dict(**dimensiones, caso=caso, mallas=mallas,
                                    sigma_viga_MPa=demanda, variacion_flecha=variacion,
                                    utilizacion=factor*max(demanda, fina["von_mises_interior_MPa"])/LIMITE)
        print(codigo, f"{fina['elementos']} elementos, flecha {fina['flecha_fem_mm']:.5f} mm, "
              f"cambio {100*variacion:.3f} %", flush=True)
    frenos = leer(carpeta, "frenos_r07.json")
    frenos_orugas = leer(carpeta, "frenos_orugas_r07.json")
    estabilizador = leer(carpeta, "estabilizadores_r07.json")
    impacto = leer(carpeta, "resumen_simscape_impacto_r07.json")
    cotas = {}
    for junta in ("J2", "J3", "J5"):
        d = frenos[junta]
        flexion = 64*d["fuerza_transversal_envolvente_N"]*d["brazo_flexion_mm"]/(pi*d["diametro_resistente_mm"]**3)
        corte = 32e3*d["par_estructural_superior_Nm"]/(pi*d["diametro_resistente_mm"]**3)
        vm = hypot(flexion, sqrt(3)*corte)
        np.testing.assert_allclose(vm, d["von_mises_envolvente_MPa"])
        cotas[f"Árbol de {junta}"] = dict(sigma_MPa=vm, fluencia_MPa=750., flexion_MPa=flexion, corte_MPa=corte)
    cotas.update({
        "Eje del freno de oruga": dict(sigma_MPa=frenos_orugas["soporte"]["eje_equivalente_por_torsion_MPa"],
                                      fluencia_MPa=frenos_orugas["soporte"]["eje_fluencia_adoptada_MPa"]),
        "Perfil de estabilizador": dict(sigma_MPa=estabilizador["tension_nominal_perfil_MPa"],
                                        fluencia_MPa=estabilizador["limite_fluencia_adoptado_MPa"]),
        "Perno M6 de estabilizador": dict(sigma_MPa=estabilizador["tension_equivalente_perno_m6_MPa"], fluencia_MPa=640.),
        "Pasador de estabilizador": dict(sigma_MPa=estabilizador["tension_equivalente_pasador_MPa"], fluencia_MPa=640.),
    })
    raiz = impacto["interfaz"]["verificacion_direccional"]["fluencia_mordaza_MPa"]
    uso = max(c["pico_utilizacion_por_modo"]["raiz_mordaza"] for c in impacto["casos"])
    assert impacto["sha256_CAD"] == huella
    cotas["Raíz de mordaza en impacto"] = dict(sigma_MPa=uso*raiz/factor, fluencia_MPa=raiz)
    def residual(perfil):
        return max(abs(nivel["reaccion_N"][perfil["caso"]["direccion"]]+perfil["caso"]["fuerza"])
                   for nivel in perfil["mallas"])

    informe = dict(revision=datos["revision"], sha256_cad=huella, E_MPa=E, nu=NU, fluencia_MPa=LIMITE,
                   factor_fluencia=factor, peso_N=peso, exceso_vertical_N=exceso_vertical,
                   muestras=len(f), fuerzas_pico_N=f.max(axis=0).tolist(), momentos_pico_Nm=m.max(axis=0).tolist(),
                   perfiles=perfiles_fem, cotas=cotas, residuo_vertical_N=max(map(residual, perfiles_fem.values())))
    (carpeta / "esfuerzos_r07.json").write_text(json.dumps(informe, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    flexibilidad(carpeta, perfiles["secciones"], datos)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida", type=Path)
    parser.add_argument("--ccx", required=True)
    args = parser.parse_args()
    comprobar(args.salida.resolve(), args.ccx)
