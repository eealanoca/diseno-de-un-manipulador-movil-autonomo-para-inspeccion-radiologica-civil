"""Ensayos ejecutables del mando manual y el centrado de la fuente."""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from mando import Mando
from telemetria import MisionVista


def verificar(out):
    banco=MisionVista(out)
    m=Mando(banco)
    inicial=m.pose.copy()
    m.comando({"accion":"manual"},0.)
    m.comando({"accion":"velocidad","v":5.,"w":0.},0.)
    m.paso(.05,.05)
    a=m.pose.copy()
    assert np.allclose(m.real,[.22,0.]) and .009 < np.linalg.norm(a[:2]-inicial[:2]) < .013
    m.paso(.251,.05)
    assert np.array_equal(a,m.pose) and not m.real.any()
    m.comando({"accion":"emergencia"},.30)
    m.comando({"accion":"manual"},.31)
    m.comando({"accion":"velocidad","v":.22,"w":.2},.32)
    m.paso(.33,.05)
    assert m.emergencia and m.modo=="pausa" and np.array_equal(a,m.pose)
    m.comando({"accion":"rearmar"},.34)
    m.paso(.35,.05)
    assert not m.emergencia and m.modo=="pausa" and not m.real.any()
    m.comando({"accion":"manual"},.50)
    m.estiba=False
    m.comando({"accion":"velocidad","v":.1,"w":0.},.51)
    m.paso(.56,.05)
    assert "Estiba" in m.motivo and np.array_equal(a,m.pose)
    m.estiba=True
    m.pose=np.array([.375,6.9,0.])
    m.comando({"accion":"velocidad","v":-.22,"w":0.},.60)
    m.paso(.65,.05)
    assert "Margen" in m.motivo and not m.real.any()
    m.comando({"accion":"autonomo"},.66)
    assert m.modo=="manual" and "referencia" in m.motivo
    m.comando({"accion":"reiniciar"},.67)
    m.comando({"accion":"autonomo"},.70)
    assert m.modo=="autonomo" and np.array_equal(inicial,m.pose)
    m.paso(.73,.05)
    assert m.t==.05

    r=banco.escena["recinto"]
    e=r["transportador_interior"]
    pt=np.asarray(r["portafuente"]["elevado_m"])
    x1,x2=e["filas_producto"][1:3]
    d=[pt[0]-x1,x2-pt[0]]
    assert np.isclose(d[0],d[1],atol=1e-10) and r["portafuente"]["orientacion_visual"]==e["sentido"]=="y"
    positions=[]
    for nombre,key in (("celda_irradiacion.sdf","elevado"),("celda_irradiacion_sumergida.sdf","sumergido")):
        sdf=ET.parse(out/nombre)
        tag=sdf.find(f"world/model[@name='portafuente_{key}']")
        coords=np.fromstring(tag.findtext("pose"),sep=" ")[:3]
        dims=np.fromstring(tag.findtext("link/visual/geometry/box/size"),sep=" ")
        assert np.allclose(coords,r["portafuente"][key+"_m"])
        assert np.allclose(dims,[.16,.60,.90])
        positions.append(coords)
    assert np.array_equal(positions[0][:2],positions[1][:2])
    dt=round(m.VIGENCIA*1000)
    d_cara=[di-(.4+.16)/2 for di in d]
    result={"manual_limitado":True,"v_max_m_s":m.MAX_V,"w_max_rad_s":m.MAX_W,"vigencia_ms":dt,
            "paro_enclavado":True,"rearme_en_pausa":True,"estiba_obligatoria":True,
            "margen_colision_m":.045,"reanudacion_validada":True,
            "fuente":{"estado_elevado_m":positions[0].tolist(),"estado_sumergido_m":positions[1].tolist(),
                      "distancia_a_centros_fila_m":d,"separacion_cara_a_caja_nominal_m":d_cara,"eje":"Y",
                      "desviacion_centro_m":float(abs(d[0]-d[1])/2)}}
    (out/"mando_m12.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
    print(result)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("salida",type=Path)
    verificar(p.parse_args().salida.resolve())
