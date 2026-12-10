"""Contrasta los acuses ROS 2, la misión y las pruebas de percepción."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import RegularGridInterpolator
from scipy.ndimage import maximum_filter


def datos(src):
    return np.genfromtxt(src/"lazo_gazebo.csv",delimiter=",",names=True)


def prueba(src, fase):
    traza=datos(src)
    t=traza["t_s"]
    pares=np.loadtxt(src/"consignas_simulink.csv",delimiter=",",ndmin=2)
    assert len(t)==len(pares)
    gz=np.column_stack([traza[k] for k in ("t_s","v_m_s","w_rad_s","fase","px_marcador",
                                          "centro_x","frente_m","rango_bastidor_m")])
    np.testing.assert_allclose(pares,gz,rtol=2e-10,atol=2e-10)
    np.testing.assert_allclose(np.diff(t),.2,atol=1e-10)
    assert int(traza["fase"][-1])==fase, (src, traza["fase"][-1])
    assert np.all(traza["v_m_s"][traza["frente_m"]<=.43]==0)
    assert np.all(abs(traza["v_m_s"])<=.46+1e-8)
    assert np.all(abs(traza["w_rad_s"])<=.63+1e-8)
    scan=np.loadtxt(src/"barridos.csv",delimiter=",",ndmin=2)
    assert scan.shape==(len(t),92)
    np.testing.assert_allclose(scan[:,0],t)
    age_lidar=t-traza["t_lidar_s"]
    age_rgb=t-traza["t_camara_s"]
    assert (age_lidar>=0).all() and age_lidar.max()<=.32+1e-9
    assert (age_rgb>=0).all() and age_rgb.max()<=.43+1e-9
    xy=np.column_stack([traza["x_m"],traza["y_m"]])
    return traza, xy, {"tiempo_s":float(t[-1]),"consignas":len(t),"fase":fase,
                       "ruta_m":float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()),
                       "edad_L_s":float(age_lidar.max()),"edad_C_s":float(age_rgb.max())}


def dosimetria(archivo, traza):
    with np.load(archivo) as m:
        axes=[(m[k][1:]+m[k][:-1])/2 for k in ("z_m","x_m","y_m")]
        nativa=m["tasa_uGy_s"]+2*m["sigma_uGy_s"]
    for _ in range(3):
        vacio=nativa==0
        nativa[vacio]=maximum_filter(nativa,size=3)[vacio]
    points=np.column_stack([.15+traza["z_m"],traza["x_m"]+.218*np.cos(traza["yaw_rad"]),
                            traza["y_m"]+.218*np.sin(traza["yaw_rad"])])
    for i,v in enumerate(axes):
        points[:,i]=np.clip(points[:,i],v[0],v[-1])
    tasas=RegularGridInterpolator(axes,nativa)(points)*1e-6
    return float(np.trapz(tasas,traza["t_s"])+traza["t_s"][0]*tasas[0])


def dec(comma, n=2):
    return f"{comma:.{n}f}".replace(".",",")


def escribir_tesis(out, datos):
    c=datos["nominal"]
    p=datos["obstaculo"]
    q=datos["sin_tarjeta"]
    propio=f"""\\begin{{table}}[H]
\\centering\\small
\\caption{{Pruebas Gazebo--ROS 2--Simulink en el JS6300.}}
\\begin{{tabularx}}{{\\linewidth}}{{@{{}}XrrX@{{}}}}
\\toprule
Ensayo & Tiempo [s] & Ruta [m] & Resultado \\\\
\\midrule
Nominal con 2 kg & {dec(c['tiempo_s'])} & {dec(c['ruta_m'])} & Inspección y retorno \\\\
Obstáculo en el laberinto & {dec(p['tiempo_s'])} & {dec(p['ruta_m'],3)} & Paro por LiDAR \\\\
Tarjeta ausente frente al bastidor & {dec(q['tiempo_s'])} & {dec(q['ruta_m'],3)} & Inspección denegada \\\\
\\bottomrule
\\end{{tabularx}}
\\end{{table}}
La inspección se confirmó a los {dec(c['inspeccion_s'])} s,
con el centro de la base a {dec(c['separacion_m'],3)} m del bastidor
y un rango LiDAR mediano de {dec(c['rango_bastidor_m'],3)} m.
El cierre de posición fue {dec(c['retorno_m']*1000,1)} mm. La deriva
vertical máxima de la planta equivalente fue {dec(c['deriva_z_m']*1000,1)} mm.
Las {c['consignas']} consignas de Simulink coincidieron con las aceptadas
por Gazebo. La máxima edad de las observaciones publicadas en estos ciclos fue
{dec(c['edad_L_s']*1000,0)} ms para el LiDAR y
{dec(c['edad_C_s']*1000,0)} ms para la cámara. La integración posterior
de \\eqref{{eq:m03-acumulada}} en la posición de la cámara dio
{dec(c['dosis_camara_Gy'])} Gy(Si) para el término fuente virtual.
"""
    out.write_text(propio)


def main(out,m12,doc):
    traza,xy,m=prueba(out,8)
    c=np.flatnonzero(traza["fase"]==4)
    assert len(c)==1 and c[0]>=9
    k=c[0]
    finales=traza[k-9:k+1]
    assert (finales["px_marcador"]>=30).all()
    np.testing.assert_allclose(finales["v_m_s"],0,atol=1e-10)
    assert (traza["fase"]==5).any()
    np.testing.assert_allclose(finales["w_rad_s"],0,atol=1e-10)
    m.update({"inspeccion_s":float(traza["t_s"][k]),
              "separacion_m":float(xy[k,0]-9.95),
              "rango_bastidor_m":float(traza["rango_bastidor_m"][k]),
              "retorno_m":float(np.linalg.norm(xy[-1]-xy[0])),
              "deriva_z_m":float(np.max(abs(traza["z_m"]))),
              "dosis_camara_Gy":dosimetria(m12/"campo/campo_si.npz",traza)})
    assert m["retorno_m"]<=.015, m["retorno_m"]
    l,_,p=prueba(out/"prueba_lidar",9)
    assert l["frente_m"][-1]<=.465 and p["ruta_m"]<.55 and l["v_m_s"][-1]==0
    q,_,sensor=prueba(out/"prueba_rgb",10)
    assert (q["px_marcador"]==0).all() and (q["v_m_s"]==0).all() and sensor["ruta_m"]<.02
    metricas={"nominal":m,"obstaculo":p,"sin_tarjeta":sensor}
    (out/"resultado_m13.json").write_text(json.dumps(metricas,indent=2)+"\n")
    escribir_tesis(doc,metricas)
    print(json.dumps(metricas,indent=2))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("salida",type=Path)
    parser.add_argument("modelo_m12",type=Path)
    parser.add_argument("informe_tex",type=Path)
    a=parser.parse_args()
    main(a.salida,a.modelo_m12,a.informe_tex)
