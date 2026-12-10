#!/usr/bin/env python3
"""Reconstruye el ensayo E02 desde el URDF y la traza de Simscape."""

import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import vtk
from matplotlib import font_manager
from matplotlib.lines import Line2D
from scipy.spatial.transform import Rotation
from vtk.util.numpy_support import vtk_to_numpy


RAIZ = Path(__file__).resolve().parents[3]
ESTUDIOS = RAIZ / "control cinematica dinamica/estudios"
ORIGEN = ESTUDIOS / "fase9_e02"
SALIDA = ESTUDIOS / "manipulacion_m15"
URDF = RAIZ / "mechanical system/estudios/fase9_e02/urdf/aether_r07_e02.urdf"
TRAZA = ORIGEN / "maniobra_2kg_e02.csv"
AZUL = "#234d6c"
ROJO = "#9a442c"


def configurar_tipografia():
    fuentes = Path("/usr/share/fonts/truetype/msttcorefonts")
    for archivo in fuentes.glob("Times_New_Roman*.ttf"):
        font_manager.fontManager.addfont(str(archivo))
    plt.rcParams.update({
        "font.family": ["Times New Roman", "Liberation Serif"],
        "font.size": 11, "mathtext.fontset": "stix",
        "axes.spines.right": False, "axes.spines.top": False,
        "pdf.fonttype": 42,
    })


def origen(elemento):
    matriz = np.eye(4)
    nodo = elemento.find("origin")
    if nodo is not None:
        matriz[:3, 3] = np.fromstring(nodo.get("xyz", "0 0 0"), sep=" ")
        rpy = np.fromstring(nodo.get("rpy", "0 0 0"), sep=" ")
        matriz[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    return matriz


def calcular_poses(modelo, datos, prefijo):
    base = np.repeat(np.eye(4)[None], len(datos), axis=0)
    base[:, :3, :3] = Rotation.from_euler("z", datos[prefijo + "yaw_rad"]).as_matrix()
    base[:, 0, 3] = datos[prefijo + "x_m"]
    base[:, 1, 3] = datos[prefijo + "y_m"]
    poses = {"base_link": base}

    # Orden topológico del URDF R07-E02, con la base planar medida por Simscape.
    for junta in modelo.findall("joint"):
        padre = junta.find("parent").get("link")
        hijo = junta.find("child").get("link")
        if hijo == "base_link":
            continue
        transformacion = poses[padre] @ origen(junta)
        if junta.get("type") == "revolute":
            eje = np.fromstring(junta.find("axis").get("xyz"), sep=" ")
            nombre = junta.get("name").replace("j", "q") + "_rad"
            giro = Rotation.from_rotvec(datos[prefijo + nombre][:, None] * eje)
            transformacion[:, :3, :3] = transformacion[:, :3, :3] @ giro.as_matrix()
        poses[hijo] = transformacion
    return poses


def cargar_visuales(modelo, escena):
    componentes = []
    for enlace in modelo.findall("link"):
        nombre = enlace.get("name")
        for visual in enlace.findall("visual"):
            malla = visual.find("geometry/mesh")
            if malla is None:
                continue
            lector = vtk.vtkSTLReader()
            lector.SetFileName(str(URDF.parent / malla.get("filename")))
            mapa = vtk.vtkPolyDataMapper()
            mapa.SetInputConnection(lector.GetOutputPort())
            actor = vtk.vtkActor()
            actor.SetMapper(mapa)
            color = visual.find("material/color")
            rgb = np.fromstring(color.get("rgba"), sep=" ")[:3]
            if nombre == "portacarga":
                rgb = (0.66, 0.29, 0.19)
            actor.GetProperty().SetColor(*rgb)
            actor.GetProperty().SetAmbient(0.23)
            actor.GetProperty().SetDiffuse(0.70)
            actor.GetProperty().SetSpecular(0.13)
            actor.GetProperty().SetSpecularPower(20)
            escena.AddActor(actor)
            componentes.append((nombre, actor, origen(visual)))
    return componentes


def mover_visuales(componentes, poses, muestra):
    for nombre, actor, visual in componentes:
        matriz = vtk.vtkMatrix4x4()
        matriz.DeepCopy((poses[nombre][muestra] @ visual).ravel())
        actor.SetUserMatrix(matriz)


def renderizar_poses(modelo, poses, muestras):
    escena = vtk.vtkRenderer()
    escena.SetBackground(1, 1, 1)
    ventana = vtk.vtkRenderWindow()
    ventana.SetOffScreenRendering(1)
    ventana.SetSize(900, 635)
    ventana.SetMultiSamples(8)
    ventana.AddRenderer(escena)
    componentes = cargar_visuales(modelo, escena)
    captura = vtk.vtkWindowToImageFilter()
    captura.SetInput(ventana)
    captura.ReadFrontBufferOff()
    camara = escena.GetActiveCamera()
    camara.ParallelProjectionOn()
    imagenes = []
    for muestra in muestras:
        mover_visuales(componentes, poses, muestra)
        x, y = poses["base_link"][muestra, :2, 3]
        centro = np.array([x + 0.13, y + 0.03, 0.43])
        camara.SetFocalPoint(*centro)
        camara.SetPosition(*(centro + (1.72, -2.45, 1.43)))
        camara.SetViewUp(0, 0, 1)
        camara.SetParallelScale(0.60)
        escena.ResetCameraClippingRange()
        ventana.Render()
        captura.Modified()
        captura.Update()
        salida = captura.GetOutput()
        ancho, alto, _ = salida.GetDimensions()
        imagen = vtk_to_numpy(salida.GetPointData().GetScalars())
        imagenes.append(imagen.reshape(alto, ancho, 3)[::-1].copy())
    ventana.Finalize()
    return imagenes


def graficar_poses(modelo, poses, datos, muestras):
    imagenes = renderizar_poses(modelo, poses, muestras)
    etiquetas = (
        "a) Extensión inicial", "b) Retracción en curso",
        "c) Transporte en estiba", "d) Extensión final",
    )
    figura, ejes = plt.subplots(2, 2, figsize=(6.05, 4.45))
    for eje, imagen, muestra, etiqueta in zip(ejes.flat, imagenes, muestras, etiquetas):
        tiempo = f'{datos["t_s"][muestra]:.1f}'.replace(".", ",")
        eje.imshow(imagen)
        eje.set_axis_off()
        eje.set_title(f"{etiqueta} · {tiempo} s", loc="left", pad=1)
    figura.subplots_adjust(left=0.02, right=0.98, bottom=0.015, top=0.925,
                           wspace=0.025, hspace=0.11)
    figura.savefig(SALIDA / "maniobra_poses_e02.pdf", dpi=190)
    plt.close(figura)


def graficar_senales(datos):
    tiempo = datos["t_s"]
    traccion = datos["traccion"].astype(bool)
    permisos = datos["manipulacion"].astype(bool)
    figura, ejes = plt.subplots(4, 1, sharex=True, figsize=(6.05, 4.62),
                               gridspec_kw={"height_ratios": [1.25, 1, 1, 0.52]})
    for eje in ejes:
        eje.set_xlim(tiempo[0], tiempo[-1])
        eje.grid(axis="y", color="#dce1e4", linewidth=0.6)
        eje.set_axisbelow(True)

    for junta, color, color_ref in [(2, AZUL, "#b5cfdc"), (3, ROJO, "#e6b9aa")]:
        medido = np.rad2deg(datos[f"q{junta}_rad"])
        referencia = np.rad2deg(datos[f"ref_q{junta}_rad"])
        ejes[0].plot(tiempo, medido, color=color, linewidth=1.55)
        ejes[0].plot(tiempo, referencia, "--", color=color_ref, linewidth=0.85)
        ejes[2].plot(tiempo, datos[f"tau{junta}_Nm"], color=color, linewidth=1.1)
    ejes[0].set_ylabel("Ángulo [°]")
    ejes[0].legend(handles=[
        Line2D([], [], color=AZUL, label="J2"), Line2D([], [], color=ROJO, label="J3"),
        Line2D([], [], color="#515151", label="Medido"),
        Line2D([], [], color="#515151", linestyle="--", label="Referencia"),
    ], ncol=4, loc="upper center", bbox_to_anchor=(0.5, 1.27),
       frameon=False, handlelength=1.35, columnspacing=1.1)
    ejes[1].plot(tiempo, 1000 * datos["error_tcp_m"], color=AZUL, linewidth=1.2)
    ejes[1].set_ylabel("Error TCP\n[mm]")
    ejes[1].set_yticks([0, 1, 2])
    ejes[1].set_ylim(-0.10, 2.85)
    ejes[2].set_ylabel("Par [N m]")
    ejes[2].set_yticks([-20, 0, 20])
    ejes[3].step(tiempo, 1 + traccion, where="post", color=AZUL, linewidth=1.05)
    ejes[3].step(tiempo, permisos, where="post", color=ROJO, linewidth=1.05)
    ejes[3].fill_between(tiempo, 1.12, 1.90, where=traccion, step="post", color=AZUL, alpha=0.8)
    ejes[3].fill_between(tiempo, 0.07, 0.89, where=permisos, step="post", color=ROJO, alpha=0.8)
    ejes[3].set_yticks([0.47, 1.51], ["Brazo", "Orugas"])
    ejes[3].set_ylim(-0.10, 2.15)
    ejes[3].tick_params(axis="y", length=0)
    ejes[3].grid(False)
    ejes[3].set_xlabel("Tiempo [s]")
    figura.align_ylabels(ejes[:3])
    figura.subplots_adjust(left=0.13, right=0.98, bottom=0.104, top=0.89, hspace=0.21)
    figura.savefig(SALIDA / "maniobra_senales_e02.pdf")
    plt.close(figura)


def verificar(datos, modelo, poses, referencia):
    prueba = json.loads((ORIGEN / "verificacion_coordinado_e02.json").read_text())
    huella = hashlib.sha256(URDF.read_bytes()).hexdigest()
    assert huella == "67a76d8bee2085cc1f0b64f95a3605c6523b51921a97b7710776a95aed036c78"
    masa = float(modelo.find("./link[@name='portacarga']/inertial/mass").get("value"))
    assert masa == 2.0
    informe = {
        "origen_urdf": str(URDF.relative_to(RAIZ)), "sha256_urdf": huella,
        "origen_traza": str(TRAZA.relative_to(RAIZ)),
        "sha256_traza": hashlib.sha256(TRAZA.read_bytes()).hexdigest(),
        "masa_carga_kg": masa, "muestras": len(datos), "duracion_s": float(datos["t_s"][-1]),
    }

    for prefijo, conjunto, caso in [("", poses, "medido"), ("ref_", referencia, "referencia")]:
        # La traza conserva el prefijo de referencia después del identificador TCP.
        nombre = "tcp_ref_" if prefijo else "tcp_"
        tcp_log = np.column_stack([datos[nombre + eje + "_m"] for eje in "xyz"])
        error = np.linalg.norm(conjunto["tool0"][:, :3, 3] - tcp_log, axis=1)
        assert error.max() < 1e-9, f"Cotejo TCP {caso}: {error.max():.9g} m"
        informe[f"error_reconstruccion_tcp_{caso}_m"] = float(error.max())

    traccion = datos["traccion"].astype(bool)
    manipulacion = datos["manipulacion"].astype(bool)
    assert len(datos) == 1489 and all(prueba["cotejos"].values())
    assert np.all(~(traccion & manipulacion))
    assert np.all(datos["estibado"][traccion])
    assert np.all(datos["base_quieta"][manipulacion])
    tcp_error = np.linalg.norm(poses["tool0"][:, :3, 3] - referencia["tool0"][:, :3, 3], axis=1)
    assert np.allclose(tcp_error, datos["error_tcp_m"], rtol=0, atol=1e-9)
    peor = np.argmax(tcp_error)
    vector_camara = poses["tool0"][:, :3, 3] - poses["camera_link"][:, :3, 3]
    local = np.einsum("nji,nj->ni", poses["camera_link"][:, :3, :3], vector_camara)
    informe.update({
        "pico_error_seguimiento_tcp_mm": float(tcp_error[peor] * 1000),
        "tiempo_pico_tcp_s": float(datos["t_s"][peor]),
        "pico_error_base_mm": float(datos["error_base_m"].max() * 1000),
        "muestras_traccion": int(traccion.sum()),
        "muestras_manipulacion": int(manipulacion.sum()),
        "muestras_con_permisos_simultaneos": int(np.sum(traccion & manipulacion)),
        "picos_par_Nm": [float(np.max(np.abs(datos[f"tau{junta}_Nm"]))) for junta in range(1, 7)],
        "pose_final_base_m_rad": [float(datos[campo][-1]) for campo in ("x_m", "y_m", "yaw_rad")],
        "tcp_final_m": poses["tool0"][-1, :3, 3].tolist(),
        "elevacion_tcp_final_desde_camara_deg": float(np.rad2deg(np.arctan2(local[-1, 2], local[-1, 0]))),
    })
    return informe


def main():
    SALIDA.mkdir(exist_ok=True)
    configurar_tipografia()
    datos = np.genfromtxt(TRAZA, delimiter=",", names=True)
    modelo = ET.parse(URDF).getroot()
    poses = calcular_poses(modelo, datos, "")
    referencia = calcular_poses(modelo, datos, "ref_")
    informe = verificar(datos, modelo, poses, referencia)
    muestras = [int(np.argmin(abs(datos["t_s"] - t))) for t in (0.0, 5.5, 17.9, 35.8)]
    informe["instantes_poses_s"] = datos["t_s"][muestras].tolist()
    (SALIDA / "verificacion_maniobras_e02.json").write_text(
        json.dumps(informe, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    graficar_poses(modelo, poses, datos, muestras)
    graficar_senales(datos)


if __name__ == "__main__":
    main()
