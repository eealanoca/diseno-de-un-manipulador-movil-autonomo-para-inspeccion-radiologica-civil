"""Coteja los estados de la celda, la nube recortada y la misión."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import vtk
from vtk.util.numpy_support import vtk_to_numpy

from campo_visual import libre, visibles


def verify(out,revision="m05"):
    info=json.loads((out/"procesamiento_visual.json").read_text())
    assert info["campo_sha256"]==sha256((out/"campo/campo_si.npz").read_bytes()).hexdigest()
    assert info["puntos_continuos"]>12*info["puntos_nativos"]
    assert info["sumergido_aire_con_puntuacion"]==0
    p=np.load(out/"sumergido/piscina_si.npz")
    assert p["tasa_Gy_h"].max()>0
    # Una línea que cruza cualquiera de las dos pantallas se rechaza.
    asserts=[([4.1,3,1],[5.1,3,1],False),([4.1,8.1,1],[5.1,8.1,1],True),
             ([6.55,3,1],[7.45,3,1],False),([6.55,1.9,1],[7.45,1.9,1],True)]
    if revision in ("m07","m08","m09"):
        asserts=[([3.05,6.65,1],[4.85,6.65,1],False),([3.05,9.7,1],[4.85,9.7,1],True),
                 ([7.2,9.4,1],[7.2,7.3,1],False),([12.8,9.3,1],[12.8,7.8,1],True)]
    if revision=="m09":
        asserts=[([1.1,6.6,1],[3.95,6.6,1],False),([1.1,10.25,1],[3.95,10.25,1],True),
                 ([7.2,9.8,1],[7.2,8.4,1],False),([12.8,10.1,1],[12.8,7.8,1],True)]
    for a,b,esperado in asserts:
        assert bool(visibles(np.array(a),np.array(b)))==esperado
    results=[]
    for surf in json.loads((out/"superficies.json").read_text()):
        verts=np.asarray(surf["vertices"])
        faces=np.asarray(surf["caras"])
        assert verts.shape[1]==faces.shape[1]==3
        tri=verts[faces]
        assert libre(verts).all() and libre(tri.mean(axis=1)).all()
        assert visibles(tri[:,[0,1,2]],tri[:,[1,2,0]]).all()
        results.append(len(faces))
    assert len(results)==6
    reader=vtk.vtkXMLImageDataReader()
    reader.SetFileName(str(out/"campo_visual.vti"))
    reader.Update()
    grid=reader.GetOutput()
    assert grid.GetDimensions()==tuple(info["malla"])
    assert vtk_to_numpy(grid.GetPointData().GetArray("soporte")).sum()==info["puntos_continuos"]
    for nombre,st in (("celda_irradiacion.sdf","elevado"),("celda_irradiacion_sumergida.sdf","sumergido")):
        u=ET.parse(out/nombre)
        names=[m.get("name") for m in u.findall("world/model")]
        assert all(c==1 for c in Counter(names).values())
        g={m.get("name"):m for m in u.findall("world/model")}
        assert {"agua_de_almacenamiento","superficie_del_agua","piscina_fondo","puente_izaje"}.issubset(g)
        assert f"portafuente_{st}" in g
        if revision in ("m07","m08","m09"):
            assert {"puerta_personal","muro_laberinto_ala_oeste",
                    "muro_laberinto_ala_norte","monorriel_carro_0","monorriel_tramo_0_0"}.issubset(g)
            if revision in ("m08","m09"):
                assert {"pedestal_medicion","cuna_medicion","cuna_resguardo"}.issubset(g)
                assert not any(k.startswith("mesa") for k in g)
                size=g["cubierta"].findtext("link/collision/geometry/box/size")
                assert float(size.split()[2])==1.60
                water=g["agua_de_almacenamiento"].findtext("link/visual/geometry/box/size")
                assert float(water.split()[2])==5.50
        if revision=="m09":
            def dim(k):
                return np.fromstring(g[k].findtext("link/collision/geometry/box/size"),sep=" ")
            wall=g["muro_laberinto_ala_oeste"]
            ctr=np.fromstring(wall.findtext("pose"),sep=" ")
            assert np.isclose(dim("muro_laberinto_ala_oeste")[0],2.10)
            assert np.isclose(ctr[0]-.5*dim("muro_laberinto_ala_oeste")[0],1.50)
            assert np.isclose(dim("muro_norte")[1],2.60)
            assert np.isclose(dim("muro_este")[0],2.60)
        else:
            assert {"muro_laberinto_1",f"puerta_{st}"}.issubset(g)
        assert len([k for k in g if k.startswith("portafuente_")])==1
    sim=json.loads((out/"multibody.json").read_text())
    assert sim["masa_portacarga_kg"]==2 and max(sim["error_max_ejes_SI"])<.001
    cases=json.loads((out/f"misiones_{revision}.json").read_text())["casos"]
    if revision in ("m07","m08","m09"):
        for case in cases.values():
            init=case["eventos"][0]
            assert (init["portafuente"],init["transporte"],init["acceso_personal"])==(
                "atascado","detenido","cerrado")
        assert cases["comercial_analogos"]["distancia_a_fuente_m"]>2.
        if revision in ("m08","m09"):
            completada=cases["comercial_analogos"]["eventos"]
            assert len([a for a in completada if a["evento"]=="monitor_instalado"
                        and a["tasa_modelo_Gy_h"]>0])==1
            assert all(a["evento"]!="monitor_instalado"
                       for a in cases["reserva_consumida"]["eventos"])
    assert abs(sim["duracion_s"]-cases["comercial_analogos"]["tiempo_simulado_s"])<.01
    assert abs(sim["muestras"]-sim["duracion_s"]/.04)<=2
    assert cases["documental"]["ruta_m"]==0
    for k in ("comercial_analogos","reserva_consumida"):
        r=cases[k]
        assert r["retorno_m"]<.015 and r["holgura_minima_m"]>=.04
        for j,b in r["presupuesto_Gy"].items():
            if b is not None:
                assert r["dosis_Gy"][j]<=b
    assert cases["comercial_analogos"]["deposito"] and not cases["reserva_consumida"]["deposito"]
    if revision=="m09":
        route=np.genfromtxt(out/"comercial_analogos.csv",delimiter=",",names=True)
        x,y=route["x_m"],route["y_m"]
        assert np.any((x<1.50)&(y>9.5)) and np.any((x>3.60)&(y>9.5))
        assert np.all((x[(y>5.0)&(y<8.7)&(x<4)]<1.50))
    airflow=json.loads((out/"ventilacion/ventilacion.json").read_text())
    assert airflow["desequilibrio_pct"]<.05
    e=json.loads((out/"visor_gamma_iv.html").read_text().split("const data=",1)[1].split(", plot=document",1)[0])
    assert len(e["superficies"])==6 and len(e["mallas"])==8
    assert {r["carga"] for r in e["frames"]}=={"en origen","retenida","depositada"}
    d={"puntos_volumen":info["puntos_continuos"],"niveles":len(results),
       "triangulos":sum(results),"cuadros_visor":len(e["frames"]),"lineas_de_aire":len(e["aire"]),
       "mallas_visor":len(e["mallas"]),"muestras_simscape":sim["muestras"],"casos_de_mision":3}
    if revision in ("m06","m07","m08","m09"):
        root=ET.parse(out/f"aether_{revision}.urdf")
        if revision in ("m07","m08","m09"):
            assert e["atasco"] and any(b["nombre"].startswith("monorriel_tramo") for b in e["sala"])
        for tag in ("link","joint"):
            names=[node.get("name") for node in root.findall(tag)]
            assert all(c==1 for c in Counter(names).values())
        hitos=["Salida","Toma","Traslado","Instalación","Retorno"] if revision in ("m08","m09") else [
            "Salida","Recogida","Traslado","Depósito","Retorno"]
        assert list(e["hitos"])==hitos
        assert list(e["hitos"].values())==sorted(e["hitos"].values())
        frames=e["frames"]
        assert [frames[e["hitos"][k]]["carga"] for k in e["hitos"]]==[
            "en origen","retenida","retenida","depositada","depositada"]
        if revision in ("m07","m08","m09"):
            escena=json.loads((out/"escena_render.json").read_text())
            pieza=escena["recinto"]["pieza"]
            assert np.allclose(np.asarray(frames[0]["m"][-1])[[3,7]],pieza["origen_xy_m"],atol=1e-4)
            assert np.allclose(np.asarray(frames[-1]["m"][-1])[[3,7]],pieza["destino_xy_m"],atol=1e-4)
            if revision in ("m08","m09"):
                assert e["nombre_carga"]=="Dosímetro" and e["mallas"][-1]["colorCaras"]
                assert e["fondo"]==-5.50 and e["paleta"][0]=="#172caa" and e["paleta"][-1]=="#ffde42"
                fila=np.asarray(frames[-1]["m"][-1])[8:12]
                base=(np.asarray(e["mallas"][-1]["v"])@fila[:3]+fila[3]).min()
                cuna=escena["recinto"]["cajas"]["cuna_medicion"]
                assert abs(base-cuna["altura_m"])<1e-4
        from PIL import Image
        with np.load(out/"campo_visual.npz") as file:
            field=file["log_visual"]
        im=np.asarray(Image.open(out/"atlas_campo.png"))[::-1]
        nx,ny,nz=field.shape
        for k in range(nz):
            x,y=(k%8)*nx,(k//8)*ny
            assert np.array_equal(im[y:y+ny,x:x+nx,1].T>0,np.isfinite(field[:,:,k]))
        d["hitos_visor"]=len(e["hitos"])
        d["capas_atlas"]=nz
    (out/f"verificacion_{revision}.json").write_text(json.dumps(d,indent=2)+"\n")
    print(d)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("salida",type=Path)
    p.add_argument("--revision",choices=("m05","m06","m07","m08","m09"),default="m05")
    a=p.parse_args()
    verify(a.salida,a.revision)
