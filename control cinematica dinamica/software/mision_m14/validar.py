"""Comprueba el balance de apoyo y el lazo Gazebo–ROS 2–Simulink."""
import argparse
import importlib.util
import json
from pathlib import Path

import numpy as np

spec=importlib.util.spec_from_file_location(
    "validacion_m13",Path(__file__).resolve().parents[1]/"mision_m13/validar.py")
m13=importlib.util.module_from_spec(spec)
spec.loader.exec_module(m13)
dec=m13.dec


def apoyos(carpeta):
    a=np.genfromtxt(carpeta/"contacto_orugas.csv",delimiter=",",names=True)
    assert len(a)>2
    assert all(np.isfinite(a[k]).all() for k in a.dtype.names)
    peso=json.loads((carpeta/"parametros.json").read_text())["masa_compuesta_kg"]*9.80665
    total=a["normal_i_N"]+a["normal_d_N"]
    assert np.all(total>0.65*peso), carpeta
    assert np.all(total<1.40*peso), carpeta
    assert np.all(a["puntos_i"]>=3) and np.all(a["puntos_d"]>=3), carpeta
    error=abs(np.mean(total)-peso)/peso
    assert error<.025, (carpeta,error)
    return a, {"peso_N":peso,"Fn_media_N":float(np.mean(total)),
               "Fn_min_N":float(np.min(total)),"Fn_max_N":float(np.max(total)),
               "N_I_min_N":float(np.min(a["normal_i_N"])),"N_I_max_N":float(np.max(a["normal_i_N"])),
               "N_D_min_N":float(np.min(a["normal_d_N"])),"N_D_max_N":float(np.max(a["normal_d_N"])),
               "error_balance":float(error),"delta_max_m":float(max(a["penetracion_max_m"])),
               "deriva_m":float(max(abs(a["z_m"]-a["z_m"][0]))),
               "roll_max_deg":float(np.max(abs(np.degrees(a["roll_rad"])))),
               "pitch_max_deg":float(np.max(abs(np.degrees(a["pitch_rad"])))),
               "v_rmse_m_s":float(np.sqrt(np.mean((a["v_medida_m_s"]-a["v_ref_m_s"])**2))),
               "w_rmse_rad_s":float(np.sqrt(np.mean((a["w_medida_rad_s"]-a["w_ref_rad_s"])**2)))}


def escribir_tesis(p,m):
    n=m["nominal"]
    o=m["obstaculo"]
    r=m["sin_tarjeta"]
    p.write_text(r"""\begin{table}[H]
\centering
\caption{Misión JS6300 con contacto entre orugas y suelo.}
\begin{tabularx}{\linewidth}{@{}XrrX@{}}
\toprule
Ensayo & Tiempo [s] & Ruta [m] & Resultado \\
\midrule
"""+fr"""Nominal con 2 kg & {dec(n['tiempo_s'])} & {dec(n['ruta_m'])} & Inspección y retorno \\
Obstáculo & {dec(o['tiempo_s'])} & {dec(o['ruta_m'],3)} & Paro por LiDAR \\
Tarjeta ausente & {dec(r['tiempo_s'])} & {dec(r['ruta_m'],3)} & Inspección denegada \\
"""+r"""\bottomrule
\end{tabularx}
\end{table}
"""+fr"""
La inspección se confirmó a los {dec(n['inspeccion_s'])} s,
a {dec(n['separacion_m'],3)} m del bastidor, con rango mediano de
{dec(n['rango_bastidor_m'],3)} m. El retorno quedó a {dec(n['retorno_m']*1000,1)} mm
del punto inicial. Coincidieron las {n['consignas']} consignas
de Simulink y Gazebo. La máxima edad de publicación fue
{dec(n['edad_L_s']*1000,0)} ms para LiDAR y
{dec(n['edad_C_s']*1000,0)} ms para cámara.

La variación vertical registrada a 5 Hz respecto del apoyo inicial pasó de
{dec(m['deriva_m13_m']*1000,1)} a {dec(n['deriva_m']*1000,3)} mm.
La reacción normal total media fue {dec(n['Fn_media_N'])} N,
con error de {dec(100*n['error_balance'],4)}\,\% respecto al peso.
La compresión máxima de un apoyo fue {dec(n['delta_max_m']*1000,2)} mm.
En el piloto a 10 ms se registró una variación máxima de
{dec(m['piloto']['deriva_m']*1000,3)} mm. La diferencia máxima al
refinar a 5 ms fue {dec(m['sensibilidad_z_piloto_m']*1000,3)} mm.
La integración posterior de \eqref{{eq:m03-acumulada}} en la cámara
dio {dec(n['dosis_camara_Gy'])} Gy(Si).
""",encoding="utf-8")


def main(out,m12,baseline,tex):
    traza,xy,d=m13.prueba(out,8)
    c=np.flatnonzero(traza["fase"]==4)
    assert len(c)==1 and c[0]>=9
    k=c[0]
    assert (traza["px_marcador"][k-9:k+1]>=30).all()
    telem,a=apoyos(out)
    np.testing.assert_allclose(telem["t_s"],traza["t_s"])
    for m, limite in (("v_medida_m_s",.008),("w_medida_rad_s",.05)):
        assert max(abs(telem[m][k-6:k+1]))<limite, (m,telem[m][k-6:k+1])
    d.update(a,separacion_m=float(xy[k,0]-9.95),inspeccion_s=float(traza["t_s"][k]),
             rango_bastidor_m=float(traza["rango_bastidor_m"][k]),
             retorno_m=float(np.linalg.norm(xy[-1]-xy[0])),
             dosis_camara_Gy=m13.dosimetria(m12/"campo/campo_si.npz",traza))
    assert d["retorno_m"]<=.015, d["retorno_m"]
    assert d["deriva_m"]<.002, d["deriva_m"]
    assert d["pitch_max_deg"]<3 and d["roll_max_deg"]<2, d
    prev=json.loads((baseline/"resultado_m13.json").read_text())
    a1,piloto=apoyos(out/"piloto")
    a2,refinado=apoyos(out/"piloto_refinado")
    diferencia=float(max(abs(a1["z_m"]-np.interp(a1["t_s"],a2["t_s"],a2["z_m"]))))
    assert diferencia<.00045, diferencia
    l,_,ob=m13.prueba(out/"prueba_lidar",9)
    _,apo=apoyos(out/"prueba_lidar")
    assert l["frente_m"][-1]<.465 and ob["ruta_m"]<.60
    ob.update(apo)
    r,_,rgb=m13.prueba(out/"prueba_rgb",10)
    _,apo=apoyos(out/"prueba_rgb")
    assert (r["px_marcador"]==0).all() and rgb["ruta_m"]<.025
    rgb.update(apo)
    all_data={"nominal":d,"obstaculo":ob,"sin_tarjeta":rgb,
              "deriva_m13_m":prev["nominal"]["deriva_z_m"],
              "piloto":piloto,"piloto_refinado":refinado,
              "sensibilidad_z_piloto_m":diferencia}
    (out/"resultado_m14.json").write_text(json.dumps(all_data,indent=2)+"\n")
    escribir_tesis(tex,all_data)
    print(json.dumps(all_data,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for name in ("salida","m12","m13","tex"):
        p.add_argument(name,type=Path)
    a=p.parse_args()
    main(a.salida,a.m12,a.m13,a.tex)
