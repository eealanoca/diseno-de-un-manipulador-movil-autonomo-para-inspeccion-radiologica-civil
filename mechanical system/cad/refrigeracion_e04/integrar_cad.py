"""Integra un cartucho térmico estanco al aire en el conjunto E02 de FreeCAD."""
from hashlib import file_digest
import json
from math import cos, pi, sin
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0,str(HERE.parent/"orugas6r"))
sys.path.insert(0,str(ROOT/"electrical system/e03"))

import FreeCAD as app
import Part
from integrar_potencia_r07 import caja, mundial, pieza, verificar, V
from extraer_planos_r07 import proyectar
from generar_portadora import PARTS
from ruta_arnes_e02 import limites, filetes, rutas_libres

P = json.loads((HERE/"configuracion.json").read_text())
HS, FA, DD, RE = (P[k] for k in ("hs","fan","ducto","receso"))
X, Y = V(1,0,0), V(0,1,0)
EX, EY, EZ = P["centro_mm"]
XF = EX+RE["saliente_mm"]
XP = XF-RE["placa_mm"]
H0 = XF+P["pad_mm"]
NB = H0+HS["base_mm"]
XB = XP-P["pad_mm"]-12.7-1-1.6
VAC_Y, VAC_Z = RE["ventana_mm"]
DIR = ROOT/"mechanical system/estudios/fase9_e04"
MODELO = ROOT/"mechanical system/estudios/fase9_e02/AETHER-R07-E02.FCStd"
AL, STEEL, RED, TAPE, PCB = (.66,.70,.74),(.26,.30,.34),(.69,.24,.17),(.30,.57,.62),(.12,.43,.29)


def huella(path):
    with path.open("rb") as handle:
        return file_digest(handle,"sha256").hexdigest()


def fusar(formas):
    return formas[0].multiFuse(formas[1:]).removeSplitter() if len(formas)>1 else formas[0]


def taladro_x(y,z,r,x=EX-5,length=35):
    return Part.makeCylinder(r,length,V(x,y,z),X)


def taladro_y(x,z,r,y,length):
    return Part.makeCylinder(r,length,V(x,y,z),Y)


def rectangulo_en_y(y, z0, z1, x0, x1):
    return Part.makePolygon([V(x,y,z) for x,z in
                            ((x0,z0),(x1,z0),(x1,z1),(x0,z1),(x0,z0))])


def perfil_aleta(z,y,height,thickness):
    r = thickness/2
    z0,z1 = z-r,z+r
    a,b,c,d,e = [V(x,y,z_) for x,z_ in ((NB,z0),(NB+height-r,z0),
                    (NB+height,z),(NB+height-r,z1),(NB,z1))]
    edges = [Part.makeLine(a,b),Part.Arc(b,c,d).toShape(),Part.makeLine(d,e),Part.makeLine(e,a)]
    return Part.Face(Part.Wire(edges)).extrude(V(0,HS["longitud_mm"],0))


def carcasa_ducto():
    half=HS["ancho_mm"]/2
    height=DD["altura_libre_mm"]
    side=DD["abertura_entrada_mm"]/2
    nc=FA["centro_normal_respecto_base_mm"]
    thickness=DD["pared_mm"]
    positions=(DD["estaciones_mm"][0],DD["estaciones_mm"][1],DD["estaciones_mm"][-1])
    outside,inside=[],[]
    for i,s in enumerate(positions):
        b = side if not i else half
        x0,x1 = (NB+nc-side,NB+nc+side) if not i else (NB, NB+height)
        inside.append(rectangulo_en_y(EY+s,EZ-b,EZ+b,x0,x1))
        outside.append(rectangulo_en_y(EY+s,EZ-b-thickness,EZ+b+thickness,
                                       x0-thickness,x1+thickness))
    duct=Part.makeLoft(outside,True,True).cut(Part.makeLoft(inside,True,True))
    recess=caja((NB-thickness-.2,EY-HS["longitud_mm"]/2,EZ-half),
                (thickness+.2,HS["longitud_mm"],2*half))
    return duct.cut(recess).removeSplitter()


def rejilla_entrada(cx,z,y):
    pieces=[Part.makeTorus(radius,.65,V(cx,y,z),Y) for radius in (6,11,16,19)]
    for sign in (-1,1):
        pieces.append(caja((cx-18,y-.55,z+sign*12-.55),(36,1.1,1.1)))
    for u in (-16,16):
        for w in (-16,16):
            xh,zh = cx+u,z+w
            unit = V(u,0,w); unit.normalize()
            side = V(-unit.z,0,unit.x)
            base = V(xh,y-.5,zh)
            corners = [base-t*unit+v*side for t,v in ((6,1.45),(1,1.45),(1,-1.45),(6,-1.45))]
            bar=Part.Face(Part.makePolygon([*corners,corners[0]])).extrude(Y)
            ear=taladro_y(xh,zh,3.3,y-.5,1)
            pieces.append(bar.fuse(ear).cut(taladro_y(xh,zh,1.75,y-.5,1)))
    return fusar(pieces)


def rodete(cx,y,cz):
    shapes = []
    for i in range(5):
        base = i*2*pi/5
        border = [(10.4,0),(14.3,.05),(18.3,.18),(17.9,.36),(13.4,.36),(10.4,.22)]
        verts = [V(cx+r*cos(base+a),y,cz+r*sin(base+a)) for r,a in border]
        shapes.append(Part.Face(Part.makePolygon([*verts,verts[0]])).extrude(Y*1.85))
    return shapes


def pasos_pcb():
    """Misma huella que PC01 de KiCad. +y de KiCad va a +Y del chasis."""
    for part in PARTS:
        if not part.pcb:
            continue
        ox,oy=part.pcb
        for p in part.pads:
            if p.drill:
                yield part.ref,p.n, EY+oy+p.y-36.5, EZ+ox+p.x-45, p.drill


def crear(doc):
    added = []
    def add(code,name,shape,material,color,op,mass=None):
        obj=pieza(doc,code,name,shape,shape.Volume*2.70e-6 if mass is None else mass,color,op)
        obj.MaterialNominal=material
        added.append(obj.Name)
        return obj

    doc.removeObject("MT01")
    front=doc.CH06
    window=caja((EX-5,EY-VAC_Y/2,EZ-VAC_Z/2),(15,VAC_Y,VAC_Z))
    mount_y=(-41.5,41.5)
    mount_z=(-34.5,34.5)
    cart_fix=[(EY+y,EZ+z) for y in mount_y for z in mount_z]
    front.Shape=mundial(front).cut(window).cut(Part.makeCompound(
        [taladro_x(y,z,2.2,EX-5,5) for y,z in cart_fix])).removeSplitter()
    front.MasaNominalKg=front.Shape.Volume*2.70e-6
    added.append(front.Name)

    # El cartucho adelanta el convertidor lo necesario para separar las bandejas.
    ey=RE["ancho_mm"]/2
    ez=RE["alto_mm"]/2
    block=caja((EX,EY-ey,EZ-ez),(RE["saliente_mm"],2*ey,2*ez))
    pocket=caja((EX-.1,EY-VAC_Y/2,EZ-VAC_Z/2),(XP-EX+.1,VAC_Y,VAC_Z))
    gasket_outer=caja((EX,EY-34.4,EZ-33.1),(.65,68.8,66.2))
    gasket_inner=caja((EX-.02,EY-32.4,EZ-31.1),(.70,64.8,62.2))
    gasket=gasket_outer.cut(gasket_inner)
    u1_fix=[(EY+y,EZ+z) for y in (-25.4,25.4) for z in (-24.13,24.13)]
    cart=block.cut(pocket).cut(gasket).cut(Part.makeCompound(
        [taladro_x(y,z,2.2,EX,RE["saliente_mm"]+1) for y,z in cart_fix] +
        [taladro_x(y,z,1.65,XP,RE["placa_mm"]) for y,z in u1_fix])).removeSplitter()
    add("TH04","Cartucho frontal con rebaje y placa conductora",cart,"Al 6061-T6",AL,
        "Fresado en dos caras, placa residual 4 mm")
    add("TH05","Junta de contorno en ranura",gasket,"Fluorosilicona, cualificación pendiente",TAPE,
        "Corte de junta, ranura de 0,65 mm",.002)
    for i,(y,z) in enumerate(cart_fix,1):
        metal=taladro_x(y,z,1.95,EX-6,RE["saliente_mm"]+6)
        head=taladro_x(y,z,3.45,XF,2.1)
        add(f"TH5{i}","Tornillo M4 del cartucho",metal.fuse(head),"Acero inox.",STEEL,"Compra",.003)
    u1=doc.U1
    case=caja((XP-P["pad_mm"]-12.7,EY-30.5,EZ-28.95),(12.7,61,57.9))
    u1.Shape=case.cut(Part.makeCompound([taladro_x(y,z,1.48,XP-P["pad_mm"]-4.65,4.65)
                                        for y,z in u1_fix]))
    added.append(u1.Name)
    pcb=doc.PC043
    stock=caja((XB,EY-36.5,EZ-45),(1.6,73,90))
    through=[(y,z,d) for _,_,y,z,d in pasos_pcb()]
    pcb.Shape=stock.cut(Part.makeCompound([taladro_x(y,z,d/2,XB-.1,1.8) for y,z,d in through]))
    pcb.Label="PC01 · Portadora PC01 E03 con taladros de KiCad"
    added.append(pcb.Name)

    for i,x in enumerate((XP-P["pad_mm"],XF),1):
        tim=caja((x,EY-30,EZ-28.45),(P["pad_mm"],60,56.9)).cut(Part.makeCompound(
            [taladro_x(y,z,1.8,x,P["pad_mm"]) for y,z in u1_fix]))
        add(f"TH0{i}","Interfaz térmica Cincon PH01",tim,"Interfaz PH01",TAPE,HS["catalogo"],.0019)

    y=EY-HS["longitud_mm"]/2
    hbl=[caja((H0,y,EZ-29),(HS["base_mm"],HS["longitud_mm"],58))]
    hbl += [perfil_aleta(EZ+b,y,HS["altura_mm"]-HS["base_mm"],HS["espesor_aleta_mm"])
            for b in HS["centros_aleta_mm"]]
    hbl_fix = [(EY+sy*HS["patron_mm"][0]/2,EZ+sz*HS["patron_mm"][1]/2)
               for sy in (-1,1) for sz in (-1,1)]
    hbl = fusar(hbl).cut(Part.makeCompound([taladro_x(yc,zc,HS["taladro_mm"]/2,H0,HS["altura_mm"])
                                           for yc,zc in hbl_fix]))
    add("HS01",HS["modelo"],hbl,"Aluminio 6063 anodizado",STEEL,HS["catalogo"],HS["masa_kg"])

    for i,(y,z) in enumerate(u1_fix,1):
        # Montaje a través de los 3 mm de la base, ambos pads y los 4 mm de la placa.
        # Modelo de interferencias del vástago a diámetro de paso.
        shank=taladro_x(y,z,1.43,NB+.75-12,12)
        washer=taladro_x(y,z,2.85,NB,.75).cut(taladro_x(y,z,1.52,NB,.75))
        head=taladro_x(y,z,2.65,NB+.75,2.4)
        add(f"TH1{i}","M3×12 y arandela de sellado",Part.makeCompound([shank,washer,head]),
            "Acero inox. y junta integrada",STEEL,"Compra, propuesta de montaje",.002)

    duct=carcasa_ducto()
    add("TH06","Conducto longitudinal exterior",duct,"Al 5052-H32",AL,
        "Ducto de 1,50 mm, secciones plegadas y uniones continuas")
    cx=NB+FA["centro_normal_respecto_base_mm"]
    y2=EY+FA["descarga_mm"]
    y1=y2-FA["longitud_mm"]
    holes=[(cx+u,EZ+w) for u in (-16,16) for w in (-16,16)]
    blank=caja((cx-20,y1,EZ-20),(40,FA["longitud_mm"],40))
    bore=taladro_y(cx,EZ,FA["diametro_aire_mm"]/2,y1,FA["longitud_mm"])
    rotor=taladro_y(cx,EZ,10.7,y1+6,11.2)
    arms=[]
    for x,z,sx,sz in ((cx-19,EZ-.9,20,1.8),(cx,EZ-.9,19,1.8),(cx-.9,EZ-19,1.8,19),
                       (cx-.9,EZ,1.8,19)):
        arms.append(caja((x,y2-4,z),(sx,1.8,sz)))
    rim=blank.cut(bore).cut(Part.makeCompound([taladro_y(x,z,1.75,y1,FA["longitud_mm"]) for x,z in holes]))
    fan=fusar([rim, rotor,*arms,*rodete(cx,y1+9,EZ)])
    add("FV01",FA["modelo"],fan,"Termoplástico y motor, envolvente",STEEL,FA["plano"],FA["masa_kg"])
    # Placa de montaje con garganta circular y patrón OEM, por el lado de aspiración.
    frameface=caja((cx-20.8,y1-1.5,EZ-20.8),(41.6,1.5,41.6))
    frameface=frameface.cut(taladro_y(cx,EZ,19,y1-1.5,1.5))
    frameface=frameface.cut(Part.makeCompound([taladro_y(x,z,1.8,y1-1.5,1.5) for x,z in holes]))
    add("TH07","Brida de ventilador 32 × 32",frameface,"Al 5052-H32",AL,"Taladrado y corte")
    add("TH08","Protección de entrada Ø38",rejilla_entrada(cx,EZ,y1-3.0),"Alambre inox.",STEEL,
        "Protección abierta representada por alambres",.003)
    bars=[taladro_x(EY+49.9,EZ+z,.65,NB,DD["altura_libre_mm"]) for z in range(-24,25,6)]
    out_frame=caja((NB-1.5,EY+49,EZ-30.5),(DD["altura_libre_mm"]+3,1.9,61)).cut(
        caja((NB,EY+48.9,EZ-29),(DD["altura_libre_mm"],2.1,58)))
    add("TH09","Rejilla de salida 58 × 19",fusar([out_frame,*bars]),"Alambre inox.",STEEL,
        "Paso nominal 6 mm, marco adosado",.010)
    # Soporte desde el frente en el lado inferior y fuera del área mojada.
    rail=caja((EX,y1+3,EZ-22.5),(cx+20.5-EX,17,2.5))
    shank=caja((EX,y1+3,EZ-24.5),(2.0,17,2.0))
    add("TH10","Soporte inferior exterior",fusar([rail,shank]),"Al 6061-T6",AL,"Plegado y fijado al frente")
    for i,(x,z) in enumerate(holes,1):
        shape=taladro_y(x,z,1.49,y1-3.5,FA["longitud_mm"]+3.1).fuse(taladro_y(x,z,2.65,y1-5.2,1.7))
        add(f"TH2{i}","Tornillo M3 del ventilador",shape,"Acero inox.",STEEL,"Compra",.002)
    return added


def arnes(doc):
    configs=json.loads((ROOT/"electrical system/e02/configuracion_e02.json").read_text())["tramos"]
    targets={"W01":"X1","W02":"X3"}
    shapes={o.Name:mundial(o) for o in doc.Objects if "Codigo" in o.PropertiesList and hasattr(o,"Shape")}
    bounds={key:limites(s.BoundBox) for key,s in shapes.items()}
    rows=[]
    for w in configs:
        name=w["id"]
        if name not in targets:
            continue
        start=targets[name]
        # Use la cara de soldadura de la placa real como referencia de servicio.
        ref="J1" if name=="W01" else "J2"
        pad_targets=[(y,z) for r,n,y,z,d in pasos_pcb() if r==ref and n]
        yc=sum(y for y,z in pad_targets)/len(pad_targets)
        zc=sum(z for y,z in pad_targets)/len(pad_targets)
        end=(XB,yc-18,zc-3,XB+1.6,yc+18,zc+3)
        route=rutas_libres(bounds[start],end,bounds.values(),w["diam_mm"]/2+.7)
        if route is None:
            rows.append({"id":name,"estado":"sin corredor común en la rejilla","centro_puerto_mm":[XB,yc,zc]})
            continue
        old=doc.getObject(name)
        pts=[V(*x) for x in route]
        rounded,radii=filetes(pts,4*w["diam_mm"])
        aristas=[]
        first=pts[0]
        for x,y,z in rounded:
            aristas.extend((Part.makeLine(first,x),Part.Arc(x,y,z).toShape()))
            first=z
        aristas.append(Part.makeLine(first,pts[-1]))
        old.Shape=Part.Wire(aristas)
        collisions=[key for key,shape in shapes.items()
                    if old.Shape.BoundBox.intersect(shape.BoundBox) and old.Shape.common(shape).Length>1e-5]
        rows.append({"id":name,"eje_mm":route,"radio_min_mm":min(radii,default=None),
                     "longitud_eje_mm":old.Shape.Length,"cruces_eje":collisions,
                     "centro_puerto_mm":[XB,yc,zc]})
    return rows


def main():
    DIR.mkdir(parents=True,exist_ok=True)
    doc=app.openDocument(str(MODELO))
    doc.Label=P["revision"]
    ids=crear(doc)
    doc.recompute()
    revisados,incidencias=verificar(doc,set(ids))
    print("CONTACTOS",revisados,incidencias,flush=True)
    (DIR/"piloto_interferencias.json").write_text(json.dumps(incidencias,indent=2)+"\n")
    if "--piloto" in sys.argv:
        return
    if incidencias:
        raise ValueError(f"Se encontraron {len(incidencias)} interferencias de montaje.")
    routes=arnes(doc)
    print("ARNÉS",routes,flush=True)
    doc.recompute()
    destination=DIR/"AETHER-R07-E04.FCStd"
    doc.saveAs(str(destination))
    reabierto=app.openDocument(str(destination))
    assert reabierto.getObject("HS01").Shape.isValid()
    step=[doc.getObject(i) for i in ids if i not in ("CH06",)]
    Part.export(step,str(DIR/"modulo_termico_e04.step"))
    objects=[]
    for code in ids:
        ob=doc.getObject(code)
        s=mundial(ob)
        objects.append({"id":code,"descripcion":ob.Label,"material":ob.MaterialNominal,
                        "proceso":ob.Proceso,"masa_kg":ob.MasaNominalKg,"caja_mm":list(limites(s.BoundBox))})
    data={"fecha":"2026-12-01","revision":P["revision"],"cad_origen_sha256":huella(MODELO),
           "cad_e04_sha256":huella(destination),"pares_boleanos":revisados,"interferencias":incidencias,
           "componentes":objects,"rutas_arnes":routes}
    (DIR/"montaje_e04.json").write_text(json.dumps(data,ensure_ascii=False,indent=2)+"\n")
    conv=[doc.getObject(i) for i in ("TH04","U1","PC043","HS01","FV01","TH06","TH07","TH10")]
    local=Part.makeCompound([mundial(p) for p in conv])
    projections={"Modulo":proyectar(local,conjunto=True)}
    for code in ("TH04","TH06","TH07","TH08","TH09","TH10","CH06"):
        projections[code]=proyectar(mundial(doc.getObject(code)),conjunto=False)
    (DIR/"proyecciones_e04.json").write_text(json.dumps(projections)+"\n")
    print("CAD E04 verificado",destination,flush=True)


if __name__ == "__main__":
    main()
