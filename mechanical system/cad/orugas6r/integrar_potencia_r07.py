"""Integración de potencia E01 en una copia del R07 y propagación al URDF."""
import csv
import json
import os
from collections import defaultdict
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET

RAIZ = Path(__file__).resolve().parents[3]
BASE = RAIZ / "build" / "retencion_r07"
SALIDA = RAIZ / "mechanical system" / "estudios" / "fase8_potencia"
os.environ["AETHER_CONFIG_CAD"] = str(BASE / "configuracion_cad.json")

import FreeCAD as app
import Part
from conjunto import agrupar, masa_inercia, propiedad
from exportar_simsolid_r07 import huella, mundial
from exportar_urdf_r06 import escribir_malla, inercia

V = app.Vector
CONFIG = json.loads(Path(__file__).with_name("potencia_r07.json").read_text())


def caja(origen, medidas):
    return Part.makeBox(*medidas, V(*origen))


def pieza(doc, id_, nombre, forma, masa, color, procedencia):
    obj = doc.addObject("Part::Feature", id_)
    doc.Equipos.addObject(obj)
    obj.Label = f"{id_} · {nombre}"
    obj.Shape = forma
    for tipo, clave, valor in (
        ("String", "Codigo", id_), ("Color", "ColorCAD", color),
        ("Float", "MasaNominalKg", masa), ("String", "MaterialNominal", "Conjunto"),
        ("String", "Proceso", procedencia),
    ):
        propiedad(obj, f"App::Property{tipo}", clave, valor)
    if obj.ViewObject is not None:
        obj.ViewObject.ShapeColor = color
    return obj


def componentes(doc):
    azul, negro, cobre = (.18,.36,.52), (.22,.22,.24), (.72,.44,.19)
    p = lambda *args: pieza(doc, *args)
    celda = CONFIG["celda"]
    x0, y0 = celda["centro_xy_mm"]
    z = celda["z_inicio_mm"]
    h = celda["longitud_max_mm"]
    radio = celda["diametro_max_mm"]/2
    for i in range(4):
        for j in range(4):
            x = x0 + (i-1.5)*celda["paso_mm"]
            y = y0 + (j-1.5)*celda["paso_mm"]
            forma = Part.makeCylinder(radio,h,V(x,y,z))
            p(f"CL{i+1}{j+1}",celda["modelo"],forma,celda["masa_kg"],azul,celda["fuente"])
    x, y, largo, ancho = -168.2, -56.0, 130.7, 112.0
    piso = caja((x,y,54),(largo,ancho,1.6))
    flancos = [caja((x,b,55.6),(largo,1.25,70.8)) for b in (y,y+ancho-1.25)]
    extremos = [caja((a,y+1.25,55.6),(1.25,ancho-2.5,70.8)) for a in (x,x+largo-1.25)]
    p("EQ01","Bandeja aislada de batería 8S2P",Part.makeCompound([piso,*flancos,*extremos]),.142,negro,"Carcasa propuesta y patines R07")
    p("BT90","Cubierta aislante desmontable",caja((x,y,126.4),(largo,ancho,1.5)),.070,negro,"Cubierta propuesta")
    # Las pletinas se representan por cada pareja eléctrica. Se deja el espacio
    # intermedio para uniones flexibles, sondas y alivio de tracción.
    for i in range(4):
        for j in range(2):
            xx=x0+(i-1.5)*celda["paso_mm"]
            yy=y0+(2*j-1.5)*celda["paso_mm"]
            p(f"BP{i+1}{j+1}","Pletina de pareja en paralelo",caja((xx-4,yy-4,z+h),(8,celda["paso_mm"]+8,.5)),.003,cobre,"Resguardo de terminales a cualificar")
    bms=CONFIG["bms"]
    p("BM01",bms["modelo"],caja(bms["origen_mm"],bms["tarjeta_mm"]),bms["masa_estimada_kg"],(.21,.49,.33),bms["fuente"])
    # Soporte aislante entre la tarjeta y la pared delantera.
    p("BM02","Guía aislante del BMS",caja((-39,-33,61),(0.25,66,54)),.006,negro,"Montaje de la tarjeta")
    f=CONFIG["fusible_principal"]
    p("FU03","Apoyo aislante del fusible",caja((-70,-112,94),(61.9,20,2)),.008,negro,"Aislamiento del borne y bandeja")
    barra=caja((-70,-112,96),(61.9,20,2.5))
    orificio=Part.makeCylinder(5.15,2.5,V(-62.25,-102,96))
    p("EQ02","Blue Sea 5191, terminal M8 y cubierta",barra.cut(orificio),.043,cobre,f["fuente_soporte"])
    p("FU01","Blue Sea 5175 MRBF 30 A",caja((-40,-112,98.5),(21,20,19)),.030,(.74,.17,.15),f["fuente"])
    p("FU02","Capuchón aislante 5191",caja((-41,-112,117.5),(28,20,25)),.012,negro,f["fuente_soporte"])
    r=CONFIG["rele"]
    p("EQ03",r["modelo"],caja(r["origen_mm"],r["dimensiones_mm"]),r["masa_kg"],negro,r["fuente"])
    p("KP02","Soporte de relé CC",caja((-70,-112,51),(50.5,50.5,2.5)),.019,(.28,.46,.33),"Reserva de soporte y terminales independientes")
    # La reserva del convertidor gira sobre su canto y comparte el piso superior.
    doc.EQ04.Shape = caja((-66,-89,94),(51,28,48))
    r=CONFIG["precarga"]
    p("RP01",r["modelo"],caja(r["origen_mm"],r["dimensiones_mm"]),.016,(.77,.53,.15),r["fuente"])
    p("RP02","Placa de disipación de precarga",caja((-70,-112,144),(50,27,1)),.004,(.58,.64,.68),"Soporte de aluminio a verificar térmicamente")
    f=CONFIG["fusibles_rama"]
    for i, (y, corriente) in enumerate(zip((64,88),f["corrientes_A"]),1):
        p(f"FR0{i}",f"{f['modelo']} · {corriente} A",caja((-69,y,137),f["dimensiones_portador_mm"]),.025,
          ((.28,.41,.63) if i==1 else (.7,.5,.21)),f["fuente"])


def ficha(obj):
    forma = mundial(obj)
    datos = masa_inercia(forma,SimpleNamespace(masa_nominal=float(obj.MasaNominalKg),objeto=obj))
    caja_ = forma.BoundBox
    return datos, dict(id=obj.Name, referencia=obj.Label.split(" · ")[-1], masa_kg=datos[0],
                       origen_mm=[caja_.XMin,caja_.YMin,caja_.ZMin], dimensiones_mm=[caja_.XLength,caja_.YLength,caja_.ZLength],
                       fuente=obj.Proceso)


def verificar(doc, cambiados):
    base = [x for x in doc.Objects if "Codigo" in x.PropertiesList and hasattr(x,"Shape")]
    formas = {x.Name: mundial(x) for x in base}
    solapes, revisados = [], 0
    for id_ in sorted(cambiados):
        forma = formas[id_]
        if not forma.isValid() or not all(s.isClosed() and s.isValid() for s in forma.Solids):
            raise ValueError(f"Sólido inválido: {id_}")
        a = forma.BoundBox
        for vecino, otra in formas.items():
            if vecino == id_ or (vecino in cambiados and vecino < id_):
                continue
            b = otra.BoundBox
            if min(a.XMax,b.XMax)-max(a.XMin,b.XMin) <= 1e-6 or min(a.YMax,b.YMax)-max(a.YMin,b.YMin) <= 1e-6 or min(a.ZMax,b.ZMax)-max(a.ZMin,b.ZMin) <= 1e-6:
                continue
            revisados += 1
            v = forma.common(otra).Volume
            if v > 1e-6:
                solapes.append([id_,vecino,v])
    return revisados, solapes



def verificar_extraccion(doc):
    """Coteja el prisma barrido al extraer EQ01 recto hacia -X."""
    piezas_pack = {"EQ01","BT90","BM01","BM02"}
    piezas_pack.update(x.Name for x in doc.Equipos.Group if x.Name.startswith(("CL","BP")))
    retirar = {"CH08","CH091","CH092"}
    caja_pack = mundial(doc.EQ01).BoundBox
    caja_pack.add(mundial(doc.BT90).BoundBox)
    recorrido = 150.0
    limites = (caja_pack.XMin-recorrido,caja_pack.YMin,caja_pack.ZMin)
    dimensiones = (caja_pack.XLength+recorrido,caja_pack.YLength,caja_pack.ZLength)
    barrido = caja(limites,dimensiones)
    bp = barrido.BoundBox
    intersecciones = []
    for obj in doc.Objects:
        if obj.Name in piezas_pack | retirar or "Codigo" not in obj.PropertiesList:
            continue
        forma = mundial(obj)
        if not bp.intersect(forma.BoundBox):
            continue
        volumen = barrido.common(forma).Volume
        if volumen>1e-6:
            intersecciones.append([obj.Name,volumen])
    return dict(carrera_mm=recorrido,dimension_pack_mm=[caja_pack.XLength,caja_pack.YLength,caja_pack.ZLength],
                puerta_retirada=sorted(retirar),solapes_mm3=intersecciones)


def exportar_urdf(doc, datos_base, salida):
    destino = salida / "urdf"
    mallas = destino / "meshes"
    mallas.mkdir(parents=True,exist_ok=True)
    origen = BASE/"urdf"
    arbol = ET.parse(origen/"aether_r07.urdf")
    raiz = arbol.getroot()
    raiz.set("name","aether_r07_e01")
    nodo = raiz.find("./link[@name='base_link']")
    for hijo in list(nodo):
        nodo.remove(hijo)
    inercia(nodo,datos_base)
    colores=defaultdict(list)
    for nombre in ("Base","Casco","Equipos","OrugaI","OrugaD","ApoyoI","ApoyoD"):
        grupo = doc.getObject(nombre)
        for obj in grupo.Group:
            if "Codigo" in obj.PropertiesList:
                fuente=doc.getObject({"TG01I":"OEMTraccionI","TG01D":"OEMTraccionD"}.get(obj.Name,"")) or obj
                colores[tuple(round(v,3) for v in obj.ColorCAD[:3])].append(mundial(fuente))
    for i,(color,formas) in enumerate(sorted(colores.items()),1):
        archivo=mallas/f"base_e01_{i:02d}.stl"
        escribir_malla(archivo,formas,.85)
        v=ET.SubElement(nodo,"visual",name=archivo.stem)
        ET.SubElement(ET.SubElement(v,"geometry"),"mesh",filename=f"meshes/{archivo.name}")
        material=ET.SubElement(v,"material",name=archivo.stem)
        ET.SubElement(material,"color",rgba=" ".join(map(str,(*color,1))))
    for fig in origen.joinpath("meshes").glob("*.stl"):
        if fig.name.startswith("base_link_"):
            continue
        s=mallas/fig.name
        if not s.exists():
            s.symlink_to(os.path.relpath(fig,s.parent))
    p=destino/"aether_r07_e01.urdf"
    ET.indent(arbol); arbol.write(p,encoding="utf-8",xml_declaration=True)
    return p


def principal():
    SALIDA.mkdir(parents=True,exist_ok=True)
    original=BASE/"AETHER-R07.FCStd"
    doc=app.openDocument(str(original))
    ids={o.Name for o in doc.Equipos.Group}
    anteriores={k:ficha(doc.getObject(k))[0] for k in ("EQ01","EQ02","EQ03","EQ04")}
    for k in ("EQ01","EQ02","EQ03"):
        doc.removeObject(k)
    componentes(doc)
    doc.recompute()
    equipos={o.Name:o for o in doc.Equipos.Group}
    cambios=set(equipos)-ids|set(anteriores)
    pares, solapes=verificar(doc,cambios)
    print(f"Pares comprobados: {pares}; solapes: {solapes}",flush=True)
    if solapes:
        raise ValueError("El montaje de potencia presenta interferencias.")
    if any("Invalid" in o.State or "Error" in o.State for o in doc.Objects):
        raise ValueError("La copia del CAD contiene un objeto con error.")
    datos=json.loads((BASE/"propiedades_r07.json").read_text())
    vieja=datos["cuerpos"]["Base"]
    aportes=[(vieja["masa"],vieja["com"],vieja["inercia"])]
    for m,c,I in anteriores.values():
        aportes.append((-m,c,[[-v for v in fila] for fila in I]))
    registros=[]
    for k in sorted(cambios):
        propiedades, fila=ficha(equipos[k])
        aportes.append(propiedades)
        registros.append(fila)
    nueva=agrupar(aportes)
    ruta=SALIDA/"AETHER-R07-E01.FCStd"
    doc.saveAs(str(ruta))
    urdf=exportar_urdf(doc,nueva,SALIDA)
    with (SALIDA/"bom_potencia.csv").open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=registros[0].keys())
        w.writeheader(); w.writerows(registros)
    informe=dict(revision=CONFIG["revision"],sha256_cad=huella(ruta),sha256_urdf=huella(urdf),
                 sha256_origen=huella(original),base=nueva,base_original=vieja,
                 pares_comprobados=pares,solapes_mm3=solapes,componentes=registros,
                 extraccion=verificar_extraccion(doc))
    (SALIDA/"integracion_potencia.json").write_text(json.dumps(informe,indent=2,ensure_ascii=False)+"\n")
    print(f"Base: {nueva['masa']:.4f} kg; CAD y URDF comprobados.",flush=True)
    app.closeDocument(doc.Name)


if __name__ == "__main__":
    principal()
