"""Submodelo de sólidos AR22 con los torsores críticos de J5."""

import argparse
from hashlib import file_digest
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

RAIZ = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(RAIZ))
from cad.fase7.fem import leer_resultados, von_mises
from cad.orugas6r.subconjuntos_criticos_r07 import cargar, columnas


def leer_malla(ruta):
    nodos, elementos = {}, {}
    with ruta.open(encoding="utf-8") as f:
        for linea in f:
            if linea.strip() == "$Nodes":
                for _ in range(int(next(f))):
                    idx, *data = next(f).split()
                    nodos[int(idx)] = [float(x) for x in data]
            elif linea.strip() == "$Elements":
                for _ in range(int(next(f))):
                    k, tipo, etiquetas, *data = map(int, next(f).split())
                    if tipo == 11:
                        conectividad = data[etiquetas:]
                        # La numeración Gmsh intercambia las dos últimas aristas.
                        elementos[k] = conectividad[:-2]+list(reversed(conectividad[-2:]))
    assert nodos and elementos
    return nodos, elementos


def conjunto(archivo, etiqueta, nodos):
    archivo.write(f"*NSET, NSET={etiqueta}\n")
    for i in range(0, len(nodos), 12):
        archivo.write(",".join(map(str,nodos[i:i+12]))+"\n")


def ecuacion(archivo, n, coeficientes):
    pares = [(1,coeficientes[0]), (3,coeficientes[1])]
    pares = sorted(((j,v) for j,v in pares if abs(v)>1e-9), key=lambda par:-abs(par[1]))
    archivo.write(f"*EQUATION\n{len(pares)}\n")
    archivo.write(",".join(f"{n},{j},{v:.12g}" for j,v in pares)+"\n")


def cargar_caso(principal, reg, x):
    from cad.orugas6r.mision_r04 import masa_carga
    from cad.orugas6r.simulacion import cadena, newton_euler

    caso = x["caso"]
    if reg == "impacto":
        r = cargar(principal / "simulaciones_criticas/impacto" / f"impacto_{caso}_r07.csv")
        j = np.argmin(np.abs(r["t_s"]-x["t_s"]))
        # Rotación AxisInvTransform de j5 verificada en el .slx, Rx(+pi/2).
        rotacion = np.array([[1,0,0],[0,0,-1],[0,1,0]])
        F = rotacion @ np.array([r[f"J5_F{eje}_N"][j] for eje in "xyz"])
        M = rotacion @ np.array([r[f"J5_M{eje}_Nm"][j] for eje in "xyz"])
        return F, M
    if reg == "estatica":
        traza = "orientacion_r07.csv" if "espacial" in caso else "trayectoria_r07.csv"
        masa = 2.5 if "p5" in caso else 2.0
    else:
        traza = "trayectoria_prueba_r07.csv" if "sobrecarga" in caso else f"control_{caso}_r07.csv"
        masa = 2.2 if "sobrecarga" in caso else 2.0
    d = cargar(principal / traza)
    j = np.argmin(np.abs(d["t_s"]-x["t_s"]))
    q = columnas(d, "q%d_rad")[j]
    v = columnas(d, "qd%d_rad_s")[j] if reg == "movimiento" else np.zeros(6)
    a = columnas(d, "qdd%d_rad_s2")[j] if reg == "movimiento" else np.zeros(6)
    datos = masa_carga(json.loads((principal/"propiedades_r07.json").read_text()), masa)
    f, m = np.empty((6,3)), np.empty((6,3))
    newton_euler(q,v,a,datos,reacciones=f,momentos=m)
    rot = cadena(q, datos)[1][4]
    return -rot.T@f[4], -rot.T@m[4]


def correr(nodos, elementos, carpeta, ccx, F, M, corte):
    coords = np.asarray(list(nodos.values()))
    ids = np.asarray(list(nodos))
    x, y, z = coords.T
    r = np.hypot(x,z)
    apoyo_m = ids[np.isclose(y,-36,atol=1e-5)]
    apoyo_p = ids[(y>=28.45)&(y<=32.55)&(abs(r-7.5)<.08)]
    contacto = (abs(y)<16)&(abs(r-9)<.08)
    carga = ids[contacto]
    freno = ids[np.isclose(y,46.85,atol=1e-5)&(r>.5)] if corte else np.zeros(0,dtype=int)
    assert min(len(apoyo_m),len(apoyo_p),len(carga))>30 and (not corte or len(freno)>30)
    carga_p = coords[contacto]
    largo = 20.
    g = np.empty((6,len(carga),3))
    g[:3] = np.eye(3)[:,None,:]
    g[3:] = np.asarray([[[0,-c,b],[c,0,-a],[-b,a,0]] for a,b,c in carga_p/largo]).transpose(1,0,2)
    g = g.reshape(6,-1)
    objetivo = np.r_[F,M*1000/largo]
    distribuida = g.T @ np.linalg.solve(g @ g.T,objetivo)
    np.testing.assert_allclose(g@distribuida,objetivo,atol=1e-8)
    carpeta.mkdir(parents=True,exist_ok=True)
    with (carpeta/"eje.inp").open("w",encoding="utf-8") as f:
        f.write("*HEADING\nAETHER R07 AR22\n*NODE\n")
        for n,p in nodos.items():
            xyz=",".join(f"{0. if abs(v)<1e-11 else v:.10g}" for v in p)
            f.write(f"{n},{xyz}\n")
        f.write("*ELEMENT, TYPE=C3D10, ELSET=EJE\n")
        for el, conectividad in elementos.items():
            f.write(",".join(map(str,[el,*conectividad]))+"\n")
        conjunto(f,"APOYOM",apoyo_m)
        conjunto(f,"REACCION",[*apoyo_m,*apoyo_p,*freno])
        conjunto(f,"CUBO",carga)
        f.write("*MATERIAL, NAME=ACERO42CrMo4\n*ELASTIC\n205000, 0.30\n")
        f.write("*SOLID SECTION, ELSET=EJE, MATERIAL=ACERO42CrMo4\n")
        for j in apoyo_p:
            a,_,c = nodos[j]
            ecuacion(f,j,(a/7.5,c/7.5))
        if corte:
            for j in apoyo_m:
                a,_,c = nodos[j]
                if np.hypot(a,c)>1:
                    ecuacion(f,j,(a/8.8,c/8.8))
            for j in freno:
                a,_,c = nodos[j]
                ecuacion(f,j,(-c/7.5,a/7.5))
        f.write("*BOUNDARY\n")
        f.write("APOYOM, 2, 2, 0\n" if corte else "APOYOM, 1, 3, 0\n")
        f.write("*STEP\n*STATIC\n*CLOAD\n")
        for idx, fxyz in zip(carga,distribuida.reshape(-1,3)):
            for j,v in enumerate(fxyz,1):
                f.write(f"{idx},{j},{v:.12g}\n")
        f.write("*NODE PRINT, NSET=CUBO\nU\n*NODE PRINT, NSET=REACCION, TOTALS=ONLY\nRF\n")
        f.write("*EL PRINT, ELSET=EJE\nS\n*END STEP\n")
    with (carpeta/"ccx.log").open("w",encoding="utf-8") as log:
        subprocess.run([ccx,"-i","eje"],cwd=carpeta,stdout=log,stderr=subprocess.STDOUT,check=True,
                       env={**os.environ,"OMP_NUM_THREADS":"1","CCX_NPROC_STIFFNESS":"1"})
    r = leer_resultados(carpeta/"eje.dat")
    assert len(r["u"]) == len(carga) and r["s"] and r["rf"] is not None
    centro_y = {el:sum(nodos[n][1] for n in c[:4])/4 for el,c in elementos.items()}
    pares = np.array([(centro_y[e],von_mises(s)) for e,s in r["s"]])
    interno = (pares[:,0]>-33)&(pares[:,0]<44)&((pares[:,0]<27)|(pares[:,0]>34))
    np.savetxt(carpeta/"tension_axial.csv",pares,delimiter=",",fmt="%.8g",header="y_mm,von_mises_MPa",comments="")
    return dict(nodos=len(nodos), elementos=len(elementos), sigma_max_MPa=float(pares[:,1].max()),
                sigma_interior_MPa=float(pares[interno,1].max()), F_N=F.tolist(), M_Nm=M.tolist(),
                u_cubo_mm=float(np.max(np.linalg.norm(list(r["u"].values()),axis=1))),
                n_apoyo_motor=len(apoyo_m), n_apoyo_opuesto=len(apoyo_p), n_par_freno=len(freno),
                fuerza_reaccion_N=r["rf"], error_resultante_N=float(np.linalg.norm(np.array(r["rf"])+F)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--ccx",required=True)
    p.add_argument("--gmsh",default="gmsh")
    args = p.parse_args()
    salida = args.salida.resolve()
    os.environ["AETHER_CONFIG_CAD"] = str(salida/"configuracion_cad.json")
    destino = salida/"simulaciones_criticas/ejes"
    geo = json.loads((destino/"geometria_ar22.json").read_text())
    with (destino/"AR22.step").open("rb") as f:
        assert file_digest(f,"sha256").hexdigest() == geo["sha256_step"]
    d = json.loads((destino.parent/"subconjuntos/resumen_subconjuntos_r07.json").read_text())
    assert d["sha256_cad"] == geo["sha256_cad"]
    (destino/"AR22.geo").write_text(
        'SetFactory("OpenCASCADE");\nDefineConstant[h = {3.0}];\nMerge "AR22.step";\n'
        'Mesh.MeshSizeMin=h;\nMesh.MeshSizeMax=h;\nMesh.MeshSizeFromCurvature=0;\n'
        'Mesh.MeshSizeFromPoints=0;\nMesh.MeshSizeExtendFromBoundary=0;\nMesh.ElementOrder=2;\n'
        'Mesh.MshFileVersion=2.2;\n',encoding="utf-8")
    resultados = {}
    for h, etiqueta in ((6.,"h60"),(4.5,"h45")):
        archivo = f"AR22_{etiqueta}.msh"
        with (destino/f"gmsh_{etiqueta}.log").open("w") as log:
            subprocess.run([args.gmsh,"AR22.geo","-setnumber","h",str(h),"-3","-format","msh2","-o",archivo],
                           cwd=destino,stdout=log,stderr=subprocess.STDOUT,check=True,env={**os.environ,"OMP_NUM_THREADS":"1"})
        nodos, elementos = leer_malla(destino/archivo)
        for regimen in ("estatica","movimiento","impacto"):
            critico = d["ejes_brazo"][regimen]["J5"]
            F,M = cargar_caso(salida,regimen,critico)
            info = correr(nodos,elementos,destino/etiqueta/regimen,args.ccx,F,M,regimen=="impacto")
            info.update(dict(h_mm=h, caso=critico["caso"], t_s=critico["t_s"], q_deg=critico["q_deg"]))
            resultados.setdefault(regimen,[]).append(info)
            print(etiqueta,regimen,info,flush=True)
    geo["regimenes"] = resultados
    (destino/"resumen_eje_r07.json").write_text(json.dumps(geo,indent=2)+"\n",encoding="utf-8")


if __name__ == "__main__":
    main()
