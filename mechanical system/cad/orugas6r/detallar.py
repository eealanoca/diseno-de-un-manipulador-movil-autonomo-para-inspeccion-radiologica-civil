"""Genera y comprueba la revisión R03 de transmisiones, anclajes y pinza."""

import argparse
from hashlib import sha256
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))

from cad.orugas6r.conjunto import (
    ALTURA_EJE, C, CONFIG, D4, D5, HX, L2, TCP, Part, V, X, Y, Z, app, construir, exportar_propiedades,
    exportar_step, guardar_json, propiedad,
)
from cad.orugas6r.detalle_base import detallar_pedestal, detallar_traccion
from cad.orugas6r.detalle_brazo import detallar_brazo
from cad.orugas6r.detalle_pinza import construir_pinza_detallada

REVISION="AETHER-M07-R03"
ART=ROOT/"build/detalle_actuadores"
FUENTES={
    "ak70-10":"https://www.cubemars.com/data/cms/202607/ak70-10-robotic-actuator-3d-drawing.zip",
    "ak80-64":"https://www.cubemars.com/data/cms/202602/ak80-64-robotic-actuator-3d-drawing.zip",
    "ak10-9-v2":"https://www.cubemars.com/data/cms/202602/ak10-9-v2-0-robotic-actuator-3d-drawing.zip",
    "ak45-10":"https://www.cubemars.com/data/cms/202602/ak45-10-robotic-actuator-3d-drawing.zip",
    "ak40-10":"https://www.cubemars.com/data/cms/202602/ak40-10-robotic-actuator-3d-drawing.zip",
    "pololu-5703":"https://www.pololu.com/file/0J1113/25d-gearmotor-3d-models.zip",
}


def referencia_superficial(m,id_,grupo,proxy,forma,origen,eje,fuente,modelo_oem="AK70-10"):
    """Mantiene visible el CAD comercial y separa su geometría de colisión."""
    objeto=m.doc.addObject("Part::Feature",id_)
    m.grupos[grupo].addObject(objeto)
    objeto.Label=f"CubeMars {modelo_oem} · CAD de proveedor"
    copia=forma.copy()
    copia.Placement=app.Placement(origen,app.Rotation(Y,eje))*copia.Placement
    objeto.Shape=copia
    propiedad(objeto,"App::PropertyString","CADProveedor",fuente)
    propiedad(objeto,"App::PropertyString","CuerpoDeCalculo",proxy)
    propiedad(objeto,"App::PropertyColor","ColorOEM",(.22,.26,.30))


def construir_detalle(proveedor, referencias=True, serie="R03"):
    if serie in ("R04","R05","R06","R07"):
        if CONFIG["revision"]!=f"AETHER-M07-{serie}":
            raise ValueError(f"{serie} necesita una configuración CAD de esa revisión.")
        from cad.orugas6r.base_r04 import detallar_base_r04, detallar_cuna_r04
        from cad.orugas6r.brazo_r04 import detallar_brazo_r04
        from cad.orugas6r.pinza_r04 import construir_pinza_r04

        m,cadena=construir(lambda m:construir_pinza_r04(m,TCP,proveedor),revision=CONFIG["revision"])
        detallar_base_r04(m)
        detallar_brazo_r04(m,proveedor)
        detallar_cuna_r04(m)
        if serie in ("R05","R06","R07"):
            from cad.orugas6r.frenos_r05 import instalar_frenos_r05
            from cad.orugas6r.frenos_aux_r05 import instalar_auxiliares_r05
            from cad.orugas6r.seguro_pinza_r05 import instalar_seguro_pinza_r05
            from cad.orugas6r.sensores_r05 import instalar_sensores_r05
            from cad.orugas6r.estabilizadores_r05 import instalar_estabilizadores
            instalar_frenos_r05(m)
            instalar_auxiliares_r05(m)
            instalar_seguro_pinza_r05(m)
            instalar_sensores_r05(m)
            instalar_estabilizadores(m)
        if serie in ("R06","R07"):
            from cad.orugas6r.frenos_oruga_r06 import instalar_frenos_oruga_r06
            from cad.orugas6r.sensores_oem_r06 import instalar_sensores_oem_r06
            instalar_sensores_oem_r06(m,proveedor)
            instalar_frenos_oruga_r06(m,proveedor)
        if serie=="R07":
            from cad.orugas6r.pinza_r07 import instalar_pinza_r07
            instalar_pinza_r07(m,proveedor)
    else:
        m,cadena=construir(lambda m:construir_pinza_detallada(m,TCP,proveedor),revision=REVISION)
        detallar_pedestal(m)
        for lado,signo in (("I",1),("D",-1)):
            detallar_traccion(m,lado,signo)
        detallar_brazo(m,proveedor)
    ak70=Part.read(str(proveedor/"ak70-10.step"))
    for lado,signo in (("I",1),("D",-1)):
        referencia_superficial(m,"OEMTraccion"+lado,"Oruga"+lado,"TG01"+lado,ak70,
                              V(-C,-53.5*signo,ALTURA_EJE),Y*(-signo),FUENTES["ak70-10"])
    referencia_superficial(m,"OEMPedestal","Casco","SU05",ak70,V(HX,0,332.75),-Z,FUENTES["ak70-10"])
    # La fijación de herramienta y su rotor comparten patrón. Los pasos se
    # abren en el adaptador, nunca se altera la geometría del proveedor.
    m.doc.AB6R.Shape=m.doc.AB6R.Shape.cut([m.doc.getObject(f"PI01T{i}").Shape for i in range(1,4)])
    m.permitir_multisolidos=getattr(m,"permitir_multisolidos",set())|{"AR12","AB2OEM","AB3OEM"}
    for archivo,modelo,fijos in (() if not referencias else (
        ("ak45-10","AK45-10",(("J4","Codo","AR18",V(L2-12.5,0,0),-X),
                             ("J5","Rollo","AR21",V(D4,-45.5,0),-Y))),
        ("ak40-10","AK40-10",(("J6","Inclinacion","AR25",V(D5-11,0,0),-X),)),
    )):
        fuente=Part.read(str(proveedor/f"{archivo}.step"))
        for id_,grupo,proxy,origen,eje in fijos:
            referencia_superficial(m,"OEM"+id_,grupo,proxy,fuente,origen,eje,FUENTES[archivo],modelo)
    m.doc.recompute()
    return m,cadena


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--salida",type=Path,default=ART)
    parser.add_argument("--proveedores",type=Path,default=ART/"proveedores")
    parser.add_argument("--verificar",action="store_true")
    parser.add_argument("--barrido",type=Path)
    parser.add_argument("--piloto",action="store_true")
    parser.add_argument("--serie",default="R03",choices=("R03","R04","R05","R06","R07"))
    a=parser.parse_args()
    destino=a.salida.resolve()
    carpeta=a.proveedores.resolve()
    if a.verificar:
        from verificar import verificar
        def constructor():
            modelo,cadena=construir_detalle(carpeta,referencias=False,serie=a.serie)
            if a.serie in ("R06","R07"):
                from cad.orugas6r.frenos_oruga_r06 import verificar_servicio_frenos_r06
                servicio=verificar_servicio_frenos_r06(modelo)
                guardar_json(destino/"verificacion_servicio_frenos_r06.json",servicio)
                if any(etapa["cruces"] for lado in servicio.values() for etapa in lado):
                    raise ValueError("La retirada de los frenos requiere revisar interferencias.")
            return modelo,cadena
        verificar(destino,a.barrido,constructor=constructor)
        return
    destino.mkdir(parents=True,exist_ok=True)
    m,cadena=construir_detalle(carpeta,referencias=not a.piloto,serie=a.serie)
    exportar_propiedades(m,cadena,destino)
    if a.serie in ("R05","R06","R07"):
        serie=a.serie.lower()
        from cad.orugas6r.parametros_frenos_r05 import especificacion
        from cad.orugas6r.seguro_pinza_r05 import parametros_seguro_pinza_r05
        from cad.orugas6r.sensores_r05 import verificar_sensores
        from cad.orugas6r.estabilizadores_r05 import datos_estabilizadores
        guardar_json(destino/f"frenos_{serie}.json",especificacion())
        guardar_json(destino/f"seguro_pinza_{serie}.json",parametros_seguro_pinza_r05())
        guardar_json(destino/f"sensores_{serie}.json",verificar_sensores(m))
        guardar_json(destino/f"estabilizadores_{serie}.json",datos_estabilizadores())
    if a.serie in ("R06","R07"):
        from cad.orugas6r.frenos_oruga_r06 import datos_frenos_oruga_r06
        guardar_json(destino/f"frenos_orugas_{a.serie.lower()}.json",datos_frenos_oruga_r06(m))
    if a.piloto:
        from itertools import combinations
        from verificar import interferencias, contener
        from geometria import postura_mesa
        for luz,q in ((120,CONFIG["estiba_deg"]),(120,postura_mesa(780)),(130,postura_mesa(780))):
            m.postura(q,luz)
            f=m.formas()
            col=interferencias(f,combinations(f,2))
            print(luz,"cruces",col,"fuera",contener(f,m),flush=True)
        return
    app.ParamGet("User parameter:BaseApp/Preferences/Document").SetInt("CountBackupFiles",0)
    m.doc.saveAs(str(destino/f"AETHER-{a.serie}.FCStd"))
    exportar_step(m,destino/f"AETHER-{a.serie}-estiba.step")
    fuentes={n:u for n,u in FUENTES.items() if a.serie=="R03" or n!="ak10-9-v2"}
    fuentes={f"{n}.step":u for n,u in fuentes.items()}
    if a.serie in ("R06","R07"):
        from cad.orugas6r.frenos_oruga_r06 import FUENTES_OEM as fuentes_frenos
        from cad.orugas6r.sensores_oem_r06 import FUENTES as fuentes_sensores
        fuentes.update(fuentes_sensores)
        fuentes.update(fuentes_frenos)
    if a.serie=="R07":
        from cad.orugas6r.pinza_r07 import FUENTES_OEM
        fuentes.update(FUENTES_OEM)
    guardar_json(destino/"procedencia_oem.json",[
        {"archivo":nombre,"proveedor":url,"sha256":sha256((carpeta/nombre).read_bytes()).hexdigest()}
        for nombre,url in fuentes.items()])
    print(m.revision,len(m.items),"elementos.")
    app.closeDocument(m.doc.Name)


if __name__=="__main__":
    main()
