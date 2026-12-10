"""Integra envolventes verificables, puntos de servicio y el eje del arnés E02."""
import json
import os
from pathlib import Path
from xml.etree import ElementTree as ET

from integrar_potencia_r07 import BASE, RAIZ, V, app, caja, ficha, huella, mundial, pieza, verificar
import Part
from collections import defaultdict
from itertools import permutations
from conjunto import agrupar
from exportar_urdf_r06 import inercia, escribir_malla

EL = RAIZ / "electrical system"
P = json.loads((EL/"e02/configuracion_e02.json").read_text())
E01 = RAIZ / "mechanical system/estudios/fase8_potencia"
SALIDA = RAIZ / "mechanical system/estudios/fase9_e02"


def intersecta(a, b):
    return all(min(getattr(a,d+"Max"),getattr(b,d+"Max"))-max(getattr(a,d+"Min"),getattr(b,d+"Min"))>1e-6
               for d in "XYZ")


def colocar(doc, id_, d, candidatos):
    obstaculos = [(ob.Name,mundial(ob)) for ob in doc.Objects if "Codigo" in ob.PropertiesList]
    for origen, dimensiones in candidatos:
        forma = caja(origen,dimensiones)
        bb = forma.BoundBox
        if bb.XMin < -171 or bb.XMax > 169 or bb.YMin < -133 or bb.YMax > 133 or bb.ZMin < 38 or bb.ZMax > 207:
            continue
        colisiones = [id2 for id2,otro in obstaculos
                      if intersecta(bb,otro.BoundBox) and forma.common(otro).Volume>1e-6]
        if not colisiones:
            print(id_,origen,dimensiones,flush=True)
            return pieza(doc,id_,d["modelo"],forma,d["masa_kg"],(.22,.37,.52),d["fuente"])
    raise ValueError(f"{id_} carece de montaje viable en los candidatos.")


def potencia(doc, modelos):
    preferidos = {
        "U1":[((x,y,z),(61,57.9,12.7)) for z in (106,55,121,138,163) for x in (-3,5,22,-66,65) for y in (-37,-89,20,63)],
        "U2":[((x,y,z),(54.5,35,90)) for x in (-66,0,22,40,60,105) for y in (-90,-85,-42,7,40,84) for z in (92,111,78)],
        "U3":[((99,32,57),(56,85,30))],
        "U4":[((-69,64,55),(60.96,17.78,11))],
        "U5":[((99,35,130),(43,75,22)),((100,30,115),(43,75,22))],
        "K0":[((x,y,z),d) for d in ((120,100,17.5),(100,120,17.5),(120,17.5,100),(17.5,120,100),(100,17.5,120)) for z in (122,141,160,181,78,54) for x in (6,-17,48,-99,-68,30) for y in (-49,0,-27,54,-112,87)],
    }
    equipos={}
    for id_ in ("U1","U3","U4","U5","K0","U2","K2","U6","U7","X1","F4","X2","X3","QF3"):
        datos=modelos[id_]
        # Reservar las elecciones libres a la zona accesible bajo las tapas.
        libres=[((x,y,z),d) for d in dict.fromkeys(permutations(datos["dimensiones_mm"])) for z in (69,91,109,131,151,171,50)
                for x in (-67,-5,29,67,-125,97) for y in (64,90,-111,-88,-54,-17,14)]
        candidatos=preferidos.get(id_,libres)
        if id_!="U1":
            candidatos=candidatos+libres
        equipos[id_]=colocar(doc,id_,datos,candidatos)
        if id_=="U1":
            bb=mundial(equipos[id_]).BoundBox
            base=(bb.XMin,bb.YMin,bb.ZMin-2)
            placa=caja(base,(bb.XLength,bb.YLength,2))
            pieza(doc,"MT01","Placa base de aluminio EN AW-6061 para U1",placa,placa.Volume*2.7e-6,
                  (.65,.68,.77),"Placa de montaje E02, evaluación térmica pendiente")
    bb=mundial(equipos["U1"]).BoundBox
    pcb=modelos["PC01"]
    equipos["PC01"]=colocar(doc,"PC01",pcb,[
        ((bb.XMin-9,bb.YMin-7,bb.ZMax+1),pcb["dimensiones_mm"]),
        ((bb.XMin,bb.YMin-5,bb.ZMax+1),pcb["dimensiones_mm"]),
    ])
    return equipos


def rutas(doc,e):
    from ruta_arnes_e02 import limites, rutas_libres, filetes
    pares=(("X1","U1"),("U1","X3"),("X3","U7"),("QF3","U2"),("U2","U3"),("F4","U6"))
    formas={o.Name:mundial(o) for o in doc.Objects if "Codigo" in o.PropertiesList}
    cajas={k:limites(v.BoundBox) for k,v in formas.items()}
    registros=[]
    for (a,b),w in zip(pares,P["tramos"]):
        r=w["diam_mm"]/2
        ruta=rutas_libres(cajas[a],cajas[b],cajas.values(),r+.7)
        if ruta is None:
            raise ValueError(f"No se encontró corredor para {w['id']} ({a} a {b}).")
        p=[V(*x) for x in ruta]
        redondeos, radios=filetes(p,4*w["diam_mm"])
        aristas=[]
        inicio=p[0]
        for x,y,z in redondeos:
            aristas.extend([Part.makeLine(inicio,x),Part.Arc(x,y,z).toShape()])
            inicio=z
        aristas.append(Part.makeLine(inicio,p[-1]))
        guia=Part.Wire(aristas)
        cable=doc.addObject("Part::Feature",w["id"])
        doc.Equipos.addObject(cable)
        cable.Label=f"{w['id']} · eje de servicio del arnés {w['seccion_mm2']} mm²"
        cable.Shape=guia
        conector=.10 if w["id"] in ("W01","W02","W03") else .07
        trayecto=guia.Length/1000
        incidencias=[]
        for k,forma in formas.items():
            if intersecta(guia.BoundBox,forma.BoundBox) and guia.common(forma).Length>1e-5:
                incidencias.append(k)
        registros.append(dict(w,cref=[a,b],puntos_mm=ruta,longitud_ida_CAD_m=trayecto,
                              longitud_ida_diseno_m=1.20*(trayecto+conector),
                              radio_objetivo_mm=4*w["diam_mm"],radio_acotado_mm=min(radios,default=999),
                              intersecciones_guia=incidencias))
        print(w["id"],round(trayecto,3),"m, radio",round(min(radios,default=999),2),incidencias,flush=True)
    return registros


def actualizar_urdf(doc, base):
    origen = E01/"urdf"
    destino=SALIDA/"urdf"
    mallas=destino/"meshes"; mallas.mkdir(parents=True,exist_ok=True)
    arbol=ET.parse(origen/"aether_r07_e01.urdf"); raiz=arbol.getroot()
    raiz.set("name","aether_r07_e02")
    nodo=raiz.find("./link[@name='base_link']")
    for sub in list(nodo):
        nodo.remove(sub)
    inercia(nodo,base)
    formas=defaultdict(list)
    for id_ in ("Base","Casco","Equipos","OrugaI","OrugaD","ApoyoI","ApoyoD"):
        for obj in doc.getObject(id_).Group:
            if "Codigo" in obj.PropertiesList:
                fuente=doc.getObject({"TG01I":"OEMTraccionI","TG01D":"OEMTraccionD"}.get(obj.Name,"")) or obj
                formas[tuple(round(v,3) for v in obj.ColorCAD[:3])].append(mundial(fuente))
    for k,(color,grupo) in enumerate(sorted(formas.items()),1):
        path=mallas/f"base_e02_{k:02}.stl"
        escribir_malla(path,grupo,.85)
        vis=ET.SubElement(nodo,"visual",name=path.stem)
        ET.SubElement(ET.SubElement(vis,"geometry"),"mesh",filename=f"meshes/{path.name}")
        ET.SubElement(ET.SubElement(vis,"material",name=path.stem),"color",rgba=" ".join(map(str,(*color,1))))
    for p in (origen/"meshes").glob("*.stl"):
        if p.name.startswith("base_e01_"):
            continue
        s=mallas/p.name
        if not s.exists():
            s.symlink_to(os.path.relpath(p,s.parent))
    ruta=destino/"aether_r07_e02.urdf"
    ET.indent(arbol); arbol.write(ruta,encoding="utf-8",xml_declaration=True)
    return ruta


def actualizar_solo_arnes():
    ruta=SALIDA/"AETHER-R07-E02.FCStd"
    manifiesto=SALIDA/"montaje_e02.json"
    doc=app.openDocument(str(ruta))
    reg=json.loads(manifiesto.read_text())
    for cable in P["tramos"]:
        doc.removeObject(cable["id"])
    arnes=rutas(doc,{})
    doc.recompute()
    if any(w["intersecciones_guia"] for w in arnes):
        raise ValueError("Una ruta atraviesa un componente.")
    doc.save()
    reg["cad_sha256"]=huella(ruta)
    reg["rutas"]=arnes
    manifiesto.write_text(json.dumps(reg,ensure_ascii=False,indent=2)+"\n")
    app.closeDocument(doc.Name)


def principal():
    SALIDA.mkdir(parents=True,exist_ok=True)
    archivo=E01/"AETHER-R07-E01.FCStd"
    doc=app.openDocument(str(archivo))
    anterior=json.loads((E01/"integracion_potencia.json").read_text())
    b=anterior["base"]
    elementos=[(b["masa"],b["com"],b["inercia"])]
    for id_ in ("EQ04","EQ05","EQ06","EQ07","EQ08"):
        (m,c,I),_=ficha(doc.getObject(id_))
        elementos.append((-m,c,[[-v for v in fila] for fila in I]))
        doc.removeObject(id_)
    doc.recompute()
    modelos={d["id"]:d for d in [P["convertidor"],*P["componentes"]]}
    equipos=potencia(doc,modelos)
    doc.recompute()
    pares,solapes=verificar(doc,set(equipos)|{"MT01"})
    print(f"Verificados {pares} pares; solapes {solapes}",flush=True)
    if solapes:
        raise ValueError("Interferencias en módulos del montaje E02")
    arnes=rutas(doc,equipos)
    doc.recompute()
    if any("Invalid" in o.State or "Error" in o.State for o in doc.Objects):
        raise ValueError("El CAD contiene objetos con error.")
    for obj in (*equipos.values(),doc.MT01):
        elementos.append(ficha(obj)[0])
    base=agrupar(elementos)
    destino=SALIDA/"AETHER-R07-E02.FCStd"
    doc.saveAs(str(destino))
    u=actualizar_urdf(doc,base)
    reg=dict(revision=P["revision"],cad_sha256=huella(destino),urdf_sha256=huella(u),
             masa_base=base,pares=pares,solapes=solapes,rutas=arnes,
             componentes=[ficha(obj)[1] for obj in (*equipos.values(),doc.MT01)])
    (SALIDA/"montaje_e02.json").write_text(json.dumps(reg,ensure_ascii=False,indent=2)+"\n")



if __name__ == "__main__":
    import argparse
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--solo-arnes",action="store_true")
    if ap.parse_args().solo_arnes:
        actualizar_solo_arnes()
    else:
        principal()
