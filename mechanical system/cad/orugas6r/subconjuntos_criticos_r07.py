"""Evalúa ejes, anclajes, apoyos y retención con trazas estáticas y dinámicas R07."""

import argparse
from hashlib import file_digest
from math import pi, sqrt
import os
from pathlib import Path
import sys

import numpy as np

RAIZ = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(RAIZ))
from cad.orugas6r.esfuerzos_r07 import leer


def cargar(ruta):
    return np.genfromtxt(ruta, delimiter=",", names=True)


def columnas(datos, patron):
    return np.column_stack([datos[patron % i] for i in range(1, 7)])


def guardar(directorio, nombre, encabezado, columnas_csv):
    np.savetxt(directorio / nombre, np.column_stack(columnas_csv), delimiter=",", fmt="%.10g",
               header=",".join(encabezado), comments="")


def maximo(serie, caso, t, demanda, *, q=None, alcanzado=None):
    i = np.argmax(demanda)
    dato = dict(serie=serie, caso=caso, t_s=float(t[i]), valor=float(demanda[i]))
    if q is not None:
        dato["q_deg"] = np.degrees(q[i]).tolist()
    if alcanzado is not None:
        dato.update({k: float(v[i]) for k, v in alcanzado.items()})
    return dato


def mejor(diccionario, codigo, candidato):
    if codigo not in diccionario or candidato["valor"] > diccionario[codigo]["valor"]:
        diccionario[codigo] = candidato


def demanda_eje(freno, f_axial, f_radial, m_flexion, torque):
    d = freno["diametro_resistente_mm"]
    brazo = freno["brazo_flexion_mm"]
    m = 1000*m_flexion + f_radial*brazo  # N mm, cota por desigualdad triangular.
    sigma_n = 4*np.abs(f_axial)/(pi*d**2)
    sigma_f = 2*32*m/(pi*d**3)
    tau = 2*16*1000*np.abs(torque)/(pi*d**3)
    return np.hypot(sigma_n+sigma_f, sqrt(3)*tau)


def brazos_ensayos(principal, destino, propiedades, frenos, apoyos, resultados):
    from cad.orugas6r.mision_r04 import masa_carga
    from cad.orugas6r.simulacion import cadena, newton_euler

    mesa = cargar(principal / "trayectoria_r07.csv")
    espacial = cargar(principal / "orientacion_r07.csv")
    pruebas = cargar(principal / "trayectoria_prueba_r07.csv")
    casos = [
        ("estatica", "mesa_2kg", mesa, 2., False),
        ("estatica", "mesa_2p5kg", mesa, 2.5, False),
        ("estatica", "espacial_2kg", espacial, 2., False),
        ("movimiento", "sobrecarga_2p2kg", pruebas, 2.2, False),
        *(("movimiento", caso, cargar(principal / f"control_{caso}_r07.csv"), 2., True)
          for caso in ("nominal", "par_externo_j2", "orientacion")),
    ]
    resultados["muestras_por_caso"] = {caso: len(traza) for _, caso, traza, _, _ in casos}
    basem = propiedades["cuerpos"]["Base"]
    basepeso = basem["masa"]*9.80665
    mb = np.cross(basem["com"], [0., 0., basepeso])
    x_r, x_f = -apoyos["apoyo_x_trasero_m"], apoyos["apoyo_x_delantero_conservador_m"]
    datos_eje = resultados["ejes_brazo"]
    for serie, caso, traza, m, _ in casos:
        datos = masa_carga(propiedades, m)
        t = traza["t_s"]
        q = columnas(traza, "q%d_rad")
        if serie == "estatica":
            v = np.zeros_like(q); a = np.zeros_like(q)
        else:
            v = columnas(traza, "qd%d_rad_s")
            a = columnas(traza, "qdd%d_rad_s2")
        F = np.empty((len(t),6,3)); M = np.empty_like(F); ejes = np.empty_like(F)
        x = np.empty(len(t)); n = np.empty_like(x)
        for i in range(len(t)):
            _, fuerza, momento = newton_euler(q[i], v[i], a[i], datos, reacciones=F[i], momentos=M[i])
            ejes[i] = cadena(q[i], datos)[2]
            n[i] = fuerza[2] + basepeso
            x[i] = -(momento+mb)[1]/n[i]
        fa = np.einsum("ijk,ijk->ij", F, ejes)
        ma = np.einsum("ijk,ijk->ij", M, ejes)
        np.testing.assert_allclose(np.linalg.norm(ejes, axis=2), 1., atol=1e-10)
        fr = np.linalg.norm(F - fa[:,:,None]*ejes, axis=2)
        mr = np.linalg.norm(M - ma[:,:,None]*ejes, axis=2)
        manos = {}
        for nombre, d in frenos.items():
            j = int(nombre[1:])-1
            sigma = demanda_eje(d, fa[:,j],fr[:,j],mr[:,j],ma[:,j])
            manos[nombre] = sigma
            registro = maximo(serie, caso, t, sigma, q=q, alcanzado={
                "F_axial_N": fa[:,j], "F_radial_N": fr[:,j], "M_flexion_Nm": mr[:,j], "T_Nm": ma[:,j]})
            mejor(datos_eje[serie], nombre, registro)
        # El ciclo de orientación es de banco. El apoyo se coteja en mesa y sobrecargas.
        if caso not in {"espacial_2kg", "orientacion"}:
            nF = n*(x-x_r)/(x_f-x_r)
            np.testing.assert_allclose(nF*x_f + (n-nF)*x_r, n*x, atol=1e-10)
            limite = maximo(serie,caso,t,nF,q=q,alcanzado={"N_total_N":n,"x_presion_m":x})
            mejor(resultados["apoyos"], serie, limite)
        else:
            nF = np.full_like(n, np.nan)
        guardar(destino, f"ejes_{caso}.csv", ("t_s", *(f"sigma_{j}_MPa" for j in manos), "N_delantera_N"),
                [t, *manos.values(), nF])


def registrar_choque(carpeta, destino, resultados, frenos):
    nombres_modos = ("guia", "apoyo_guia", "casquillo", "raiz_mordaza", "llave", "cajera")
    meta = leer(carpeta, "resumen_simscape_impacto_r07.json")
    ejes_impacto = resultados["ejes_brazo"]["impacto"]
    juntas_impacto = resultados["juntas_impacto"]
    retencion = resultados["retencion_impacto"]
    for escenario in meta["casos"]:
        caso = escenario["caso"]+"_"+escenario["escenario"]
        d = cargar(carpeta / f"impacto_{caso}_r07.csv")
        q = columnas(d, "q%d_rad")
        t = d["t_s"]
        maximos = escenario["maximos_articulares"]
        manos = {}
        for j in range(1,7):
            nombre = f"J{j}"
            f = np.column_stack([d[f"{nombre}_F{eje}_N"] for eje in "xyz"])
            m = np.column_stack([d[f"{nombre}_M{eje}_Nm"] for eje in "xyz"])
            df = np.linalg.norm(f,axis=1); dm = np.linalg.norm(m,axis=1)
            pico_f = maximo("impacto",caso,t,df,q=q)
            pico_m = maximo("impacto",caso,t,dm,q=q)
            np.testing.assert_allclose([pico_f["valor"],pico_m["valor"]],
                                       [maximos["fuerza_N"][j-1],maximos["momento_Nm"][j-1]], rtol=1e-8)
            mejor(juntas_impacto["fuerza"],nombre,pico_f)
            mejor(juntas_impacto["momento"],nombre,pico_m)
            if nombre in frenos:
                radial = np.linalg.norm(f[:,:2],axis=1)
                flexion = np.linalg.norm(m[:,:2],axis=1)
                sigma = demanda_eje(frenos[nombre], f[:,2],radial,flexion,m[:,2])
                manos[nombre] = sigma
                mejor(ejes_impacto,nombre,maximo("impacto",caso,t,sigma,q=q,alcanzado={
                    "F_axial_N": f[:,2], "F_radial_N": radial, "M_flexion_Nm": flexion, "T_Nm": m[:,2]}))
        modos = [d[f"U_{clave}"] for clave in nombres_modos]
        np.testing.assert_allclose(np.maximum.reduce(modos),d["utilizacion_retencion"],atol=1e-8)
        for clave, uso in zip(nombres_modos, modos):
            mejor(retencion,clave,maximo("impacto",caso,t,uso,q=q))
        guardar(destino, f"ejes_impacto_{caso}.csv", ("t_s", *(f"sigma_{j}_MPa" for j in manos)), [t,*manos.values()])


def orugas_ensayos(principal, carpeta, destino, resultados):
    datos = leer(carpeta, "resumen_pendiente_r07.json")
    radio = datos["radio_m"]
    masa = datos["masa_traslado_kg"]
    soporte = leer(principal, "frenos_orugas_r07.json")["soporte"]
    for c in datos["casos"]:
        caso = c["caso"]
        d = cargar(carpeta / f"pendiente_{caso}_r07.csv")
        t = d["t_s"]
        theta = c["pendiente_deg"]*pi/180
        sigma = []
        for lado in ("I","D"):
            freno = np.abs(d[f"freno_{lado}_Nm"])
            contacto = np.abs(d[f"adherencia_{lado}_N"])
            torsion = freno*soporte["eje_equivalente_por_torsion_MPa"]/soporte["par_comprobacion_Nm"]
            mejor(resultados["orugas"]["freno"], lado, maximo("pendiente",caso,t,freno))
            mejor(resultados["orugas"]["contacto"], lado, maximo("pendiente",caso,t,contacto))
            mejor(resultados["orugas"]["eje_torsion"], lado, maximo("pendiente",caso,t,torsion))
            sigma.append(torsion)
        equilibrio = masa*9.80665*np.sin(theta)*radio/2
        resultados["orugas"]["equilibrio_estatico_Nm"].setdefault(str(c["pendiente_deg"]), abs(equilibrio))
        guardar(destino, f"ejes_orugas_{caso}.csv", ("t_s","sigma_I_MPa","sigma_D_MPa"), [t,*sigma])


def calcular(principal):
    import json

    os.environ["AETHER_CONFIG_CAD"] = str(principal / "configuracion_cad.json")
    campana = principal / "simulaciones_criticas"
    destino = campana / "subconjuntos"
    destino.mkdir(parents=True,exist_ok=True)
    with (principal / "AETHER-R07.FCStd").open("rb") as f:
        cad = file_digest(f,"sha256").hexdigest()
    assert cad == leer(campana / "impacto", "resumen_simscape_impacto_r07.json")["sha256_CAD"]
    d = leer(principal,"propiedades_r07.json")
    f = leer(principal,"frenos_r07.json")
    resultado = dict(sha256_cad=cad, ejes_brazo={s:{} for s in ("estatica","movimiento","impacto")},
        juntas_impacto={"fuerza":{},"momento":{}}, retencion_impacto={}, apoyos={},
        orugas={s:{} for s in ("freno","eje_torsion","contacto","equilibrio_estatico_Nm")})
    brazos_ensayos(principal,destino,d,f,leer(principal,"estabilizadores_r07.json"),resultado)
    registrar_choque(campana / "impacto",destino,resultado,f)
    orugas_ensayos(principal,campana / "orugas",destino,resultado)
    (destino/"resumen_subconjuntos_r07.json").write_text(json.dumps(resultado,indent=2)+"\n",encoding="utf-8")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    calcular(p.parse_args().salida.resolve())
