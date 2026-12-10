"""AETHER M07 R02. Sólidos de fabricación, alojamientos y cadena de juntas en FreeCAD."""

import argparse
import csv
from collections import Counter
from dataclasses import dataclass
from itertools import pairwise
import json
from math import cos, pi, sin
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from cad.fase7.ensamblaje import app, Part, Import, V, X, Y, Z, caja, cilindro, anillo
from cad.fase7.ensamblaje import agrupar, matriz_3, vector, perforar, propiedad, guardar_json

from cad.orugas6r.geometria import CONFIG, HUELLA_CONFIG
G = CONFIG["geometria_mm"]
REV = CONFIG["revision"]
P = G["paso_eslabon"]
N = G["dientes_motriz"]
RADIO = P/(2*sin(pi/N))
RECTOS = (G["eslabones_por_oruga"]-N)//2
C = RECTOS*P/2
ALTURA_EJE = RADIO+8
GY = G["centro_y_oruga"]
ZP = G["altura_tapa"]
HX = G["hombro_x"]
HZ = G["hombro_z"]
L1, L2 = G["largo_1"], G["largo_2"]
D4, D5, TCP = G["eje4_a_eje5"], G["eje5_a_eje6"], G["eje6_a_tcp"]
VERTICAL_GIRO = 334

COLORES = {
    "naranja": (0.86,0.34,0.09), "grafito": (0.17,0.20,0.23),
    "metal": (0.65,0.69,0.74), "acero": (0.34,0.40,0.46),
    "arena": (0.80,0.68,0.44), "cable": (0.24,0.30,0.33),
    "azul": (0.22,0.42,0.53), "verde": (0.29,0.47,0.36), "peligro": (0.74,0.16,0.13)
}


def patron(x,y,radio,z,cantidad=6):
    return [(x+radio*cos(2*pi*i/cantidad), y+radio*sin(2*pi*i/cantidad), z)
            for i in range(cantidad)]


def pieza_cuadrada_hueca(inicio, tamanio, pared, eje=0):
    interior = [t-2*pared for t in tamanio]
    interior[eje] = tamanio[eje]+2
    punto = [p+pared for p in inicio]
    punto[eje] = inicio[eje]-1
    return caja(inicio,tamanio).cut(caja(punto,interior))


def hexagonal(centro,radio,altura,eje=Z):
    verts = [V(radio*cos(pi*i/3),radio*sin(pi*i/3),0) for i in range(6)]
    forma = Part.Face(Part.makePolygon([*verts,verts[0]])).extrude(V(0,0,altura))
    forma.Placement = app.Placement(V(*centro),app.Rotation(Z,eje))
    return forma


def cavidad_chapa(origen,tamanio,espesor):
    pos = tuple(p+espesor for p in origen)
    dim = tuple(d-2*espesor for d in tamanio)
    return caja(origen,tamanio).cut(caja(pos,dim))


@dataclass
class Fila:
    grupo: str
    objeto: object
    familia: str
    masa_nominal: float | None
    retirable: bool


class Modelo:
    def __init__(self, revision=REV):
        self.revision=revision
        self.doc=app.newDocument(revision.replace("-","_"))
        self.doc.Label="AETHER · orugas y manipulador 6R"
        self.grupos={}
        self.items=[]
        self.reservas=[]
        self.celdas={}
        self.hoja=self.doc.addObject("Spreadsheet::Sheet","Parametros")
        self.hoja.Label="Posturas y referencias del ensamblaje"
        self.hoja.set("A1",revision)
        self.hoja.set("B1","Valor")
        self.hoja.set("C1","Función")
        self.hoja.setColumnWidth("A",150)
        self.hoja.setColumnWidth("B",100)
        self.hoja.setColumnWidth("C",530)
        self.hoja.setBackground("A1:C1",(0.95,0.79,0.65))
        for i,(alias,valor,detalle) in enumerate(zip(
                ("AngBase","AngHombro","AngCodo","AngRollo","AngInclinacion","AngBrida"),
                CONFIG["estiba_deg"],
                ("J1 giro de pedestal (+Z), grados","J2 hombro (-Y), grados","J3 codo (-Y), grados",
                 "J4 giro del antebrazo (+X), grados","J5 inclinación del útil (-Y), grados",
                 "J6 giro de brida (+X), grados")),2):
            self.celda(i,alias,str(valor),detalle)
        self.celda(8,"LuzPinza","120 mm","Separación de caras internas. 130 mm en apertura; 120 mm con bloque.")
        self.celda(10,"LongBrazo",f"{L1} mm","Cota de revisión entre hombro y codo. Regenerar el diseño para cambiarla.")
        self.celda(11,"LongAntebrazo",f"{L2} mm","Cota de revisión entre codo y J4. Regenerar el diseño para cambiarla.")
        self.doc.recompute()

    def celda(self,fila,alias,valor,detalle):
        self.hoja.set(f"A{fila}",alias)
        self.hoja.set(f"B{fila}",valor)
        self.hoja.setAlias(f"B{fila}",alias)
        self.hoja.set(f"C{fila}",detalle)
        self.celdas[alias]=f"B{fila}"

    def grupo(self,nombre,titulo,padre=None,desp=None,eje=None,angulo=None):
        obj=self.doc.addObject("App::Part",nombre)
        obj.Label=titulo
        if padre:
            self.grupos[padre].addObject(obj)
        if desp is not None:
            obj.Placement=app.Placement(V(*desp),app.Rotation())
        if angulo:
            x,y,z=desp
            a,b,c=eje
            expr=(f"placement(vector({x:g} mm; {y:g} mm; {z:g} mm); "
                  f"rotation(vector({a:g}; {b:g}; {c:g}); (Parametros.{angulo} + 360) * 1 deg))")
            obj.setExpression("Placement",expr)
        self.grupos[nombre]=obj
        return obj

    def pieza(self,grupo,codigo,titulo,forma,material,color,proceso,masa=None,familia=None,retirable=False):
        obj=self.doc.addObject("Part::Feature",codigo)
        self.grupos[grupo].addObject(obj)
        obj.Label=f"{codigo} · {titulo}"
        obj.Shape=forma
        propiedad(obj,"App::PropertyString","Codigo",codigo)
        propiedad(obj,"App::PropertyString","MaterialNominal",material)
        propiedad(obj,"App::PropertyString","Proceso",proceso)
        propiedad(obj,"App::PropertyFloat","MasaNominalKg",masa or 0)
        propiedad(obj,"App::PropertyColor","ColorCAD",COLORES[color])
        self.items.append(Fila(grupo,obj,familia or codigo,masa,retirable))
        return obj

    def reserva(self,codigo,titulo,origen,tamanio,direccion,modulo,marco="Base"):
        obj=self.doc.addObject("Part::Feature","RV"+codigo)
        grupo="Espacios" if marco=="Base" else "Espacios"+marco
        if grupo not in self.grupos:
            self.grupo(grupo,f"Envolventes de integración del conjunto {marco}",marco)
        self.grupos[grupo].addObject(obj)
        obj.Label=f"{codigo} · {titulo}"
        obj.Shape=caja(origen,tamanio)
        propiedad(obj,"App::PropertyString","Acceso",direccion)
        self.reservas.append(dict(id=codigo,nombre=titulo,origen_mm=origen,dimensiones_mm=tamanio,
                                  acceso=direccion,contenido=modulo,marco=marco))

    def postura(self,q,luz=120):
        for alias, angulo in zip(tuple(self.celdas)[:6],q):
            self.hoja.set(self.celdas[alias],f"{angulo:.11f}")
        self.hoja.set(self.celdas["LuzPinza"],f"{luz} mm")
        self.doc.recompute()

    def formas(self,predicado=lambda fila:True):
        marcos={k:g.getGlobalPlacement() for k,g in self.grupos.items()}
        formas={}
        for fila in self.items:
            if predicado(fila):
                forma=fila.objeto.Shape.copy()
                forma.Placement=marcos[fila.grupo]*forma.Placement
                formas[fila.objeto.Name]=forma
        return formas


def construir_casco(m):
    p=lambda *a,**k:m.pieza("Casco",*a,**k)
    piso=G["piso_casco"]
    bolsillos=[caja((-172,y-3,piso-1),(97,69,8)) for y in (-133,73)]
    p("CH01","Piso de casco con rebajes de motor",caja((-172,-134,piso),(344,268,4)).cut(bolsillos),
      "Al 6061-T6","grafito","Corte, fresado y unión de copas")
    for lado, sign in (("D",-1),("I",1)):
        y=73 if sign>0 else -133
        cuna=caja((-172,y,17),(96,60,17)).cut(caja((-171.5,y+1 if sign>0 else y-3,20),(94.5,63,18)))
        p("CH02"+lado,"Copa inferior y patín de motor",cuna,"Al 6061-T6","grafito","Plegado y soldadura")
        ypared=134 if sign>0 else -138
        origen=(-126,ypared,ALTURA_EJE)
        vano=caja((-172,ypared,20),(94,4,94))
        pared=caja((-174,ypared,20),(348,4,188)).cut(vano)
        p("CH03"+lado,"Costado estructural con registro motriz",pared,
          "Al 6061-T6","naranja","Corte y plegado")
        p("CH03T"+lado,"Tapa de extracción del motor con paso de eje",vano.cut(cilindro(origen,13,4,Y)),
          "Al 6061-T6","grafito","Registro atornillado y junta",retirable=True)
        p("CH04"+lado,"Larguero de refuerzo 15×25×2",pieza_cuadrada_hueca((-80,-133 if sign<0 else 118,44),
          (249,15,25),2),"Al 6061-T6","acero","Corte y montaje")
        p("CH05"+lado,"Carril superior para tapa",caja((-171,-133 if sign<0 else 119,193),(341,14,10)),
          "Al 6061-T6","acero","Fresado")
    p("CH06","Mamparo anterior",caja((170,-134,38),(4,268,170)),
      "Al 6061-T6","naranja","Corte con retornos",retirable=True)
    posterior=caja((-176,-134,38),(4,268,170)).cut(caja((-176,-59,51),(4,118,82)))
    p("CH07","Mamparo trasero y vano de batería",posterior,"Al 6061-T6","naranja","Corte y plegado")
    p("CH08","Puerta extraíble de batería",caja((-180,-63,47),(4,126,90)),
      "Al 6061-T6","naranja","Corte y plegado",retirable=True)
    for i,y in enumerate((-48,48),1):
        p(f"CH09{i}","Cierre de puerta",caja((-184,y-5,84),(4,10,20)),
          "Acero","acero","Compra",retirable=True)
    p("CH10","Travesaño inferior de mástil",pieza_cuadrada_hueca((35,-118,76),(50,236,27),3,eje=1),
      "Al 6061-T6","metal","Corte y taladrado")
    p("CH11","Travesaño superior de mástil",pieza_cuadrada_hueca((35,-118,173),(50,236,35),3,eje=1),
      "Al 6061-T6","metal","Corte y taladrado")
    for i,y in enumerate((-112,98),1):
        p(f"CH12{i}","Columna de ruta de carga",pieza_cuadrada_hueca((48,y,103),(24,14,70),2,eje=2),
          "Al 6061-T6","metal","Corte y fijación")
    # Una tapa por zona de servicio. La superior central queda bajo el pedestal.
    p("TA01","Tapa trasera desmontable",caja((-172,-134,208),(168,268,4)),
      "Al 6061-T6","naranja","Corte CNC",retirable=True)
    p("TA02","Puente superior del pedestal",perforar(caja((-4,-134,208),(129,268,6)),
      patron(HX,0,49,208,8),3.2,6),"Al 6061-T6","grafito","Corte, taladrado")
    p("TA03","Tapa delantera desmontable",caja((125,-134,208),(48,268,4)),
      "Al 6061-T6","naranja","Corte CNC",retirable=True)
    p("SU01","Pie acanalado de torre",perforar(caja((HX-55,-55,214),(110,110,10)),
      patron(HX,0,49,214,8),3.2,10),"Al 6061-T6","acero","Fresado")
    for i,(x,y,z) in enumerate(patron(HX,0,49,208,8),1):
        fijacion=cilindro((x,y,z),3,16).fuse(hexagonal((x,y,224),5.6,4))
        p(f"SU02{i}","Tornillo pasante de torre M6",fijacion,"Acero","metal","Compra")
    p("SU03","Torre hueca 56×58×3",pieza_cuadrada_hueca((HX-28,-29,224),(56,58,50),3,eje=2),
      "Al 6061-T6","grafito","Corte y soldadura")
    p("SU04","Plato superior de torre",anillo((HX,0,274),53,18,9),
      "Al 6061-T6","acero","Torneado")
    p("SU05","Estator de giro J1",anillo((HX,0,283),44.5,15,50.25),
      "Conjunto","grafito","Integración AK70-10 con salida superior",0.521)
    p("SU07","Conector de salida del pedestal",caja((HX-7,44.5,300),(14,12,10)),
      "Conjunto","cable","Reserva de acople blindado con sujetacable",0.021)
    m.reserva("10","J1, motor y salida de cables",(HX-46,-46,282),(92,109,52),
      "+Z tras retirar el brazo y la brida superior","SU05 SU07")
    p("SU06","Aro exterior de rodamiento de giro",anillo((HX,0,333.25),49,35,8),
      "Acero","acero","Cartucho de giro")
    for i,y in enumerate((-96,78),1):
        p(f"CH13{i}","Parachoques y anclaje delantero",caja((174,y,73),(10,18,100)),
          "Poliuretano","grafito","Moldeo, placa posterior",retirable=True)
    construir_equipos(m)


def construir_equipos(m):
    p=lambda *a,**k:m.pieza("Equipos",*a,**k)
    # Un acceso con holgura explícita por sistema, ejes del casco en mm.
    zonas=[
      ("01","Batería 24 V y BMS",(-169,-58,48),(132,116,88),"-X por puerta trasera","EQ01"),
      ("02","Protección y conversión",(-71,-116,48),(67,57,117),"+Z, extraer la bandeja o primero el convertidor","EQ02 EQ03 EQ04"),
      ("03","Control y distribución CAN",(-71,59,48),(67,57,115),"+Z, extraer la bandeja o primero el distribuidor","EQ05 EQ06"),
      ("04","Computación, red y registro",(92,27,49),(76,95,142),"+X por mamparo frontal desmontable","EQ07 EQ08"),
      ("05","Instrumentación gamma",(92,-123,50),(76,91,119),"+X por mamparo frontal; desconexión M12","EQ09"),
      ("06","Paso central y servicio de arnés",(-34,-27,142),(205,54,28),"+Z por tapas; bajo el puente de torre","CA01 CA02"),
      ("07","Percepción de navegación",(130,-50,212),(43,100,78),"+Z desmontando el soporte separado","EQ10 EQ11"),
      ("08","Motorreductor de oruga izquierdo",(-172,74,20),(92,60,93),"+Y tras retirar módulo izquierdo","TG01I"),
      ("09","Motorreductor de oruga derecho",(-172,-134,20),(92,60,93),"-Y tras retirar módulo derecho","TG01D")
    ]
    for z in zonas:
        m.reserva(*z)
    p("EQ01","Batería encapsulada con BMS y asa",caja((-165,-50,54),(115,100,68)),
      "Conjunto","azul","Reserva 24 V con desconexión trasera",1.62)
    for i,y in enumerate((-57,51),1):
        p(f"EQ01R{i}","Corredera de bandeja de batería",caja((-169,y,48),(131,6,6)),
          "Al 6061-T6","metal","Corte y atornillado")
    p("EQ02","Fusible principal y seccionador",caja((-70,-112,51),(29,42,26)),
      "Conjunto","peligro","Reserva con paso superior para bornes",0.17)
    p("EQ03","Contactor y pre-carga",caja((-37,-112,51),(29,43,36)),
      "Conjunto","grafito","Reserva con carril",0.18)
    p("EQ04","Convertidor 24 V a auxiliares",caja((-64,-111,94),(51,48,28)),
      "Conjunto","metal","Placa térmica y conectores",0.20)
    p("EQ05","Controlador de seguridad y aislamiento CAN",caja((-66,63,54),(54,51,37)),
      "Conjunto","azul","Envolvente con acceso a bornes",0.20)
    p("EQ06","Distribuidor de potencia de seis ejes",caja((-65,63,104),(51,51,30)),
      "Conjunto","peligro","Envolvente con bornes independientes",0.18)
    p("EQ07","Módulo de cómputo y almacenamiento",caja((98,34,57),(62,76,63)),
      "Conjunto","acero","Envolvente atornillada a soporte térmico",0.38)
    p("EQ08","Conmutador de comunicaciones y radio",caja((98,34,130),(62,77,33)),
      "Conjunto","azul","Módulo RF con paso a antena",0.22)
    p("EQ09","Detector gamma y front-end",caja((100,-115,58),(58,76,70)),
      "Conjunto","arena","Reserva de instrumento con bandeja",0.53)
    p("EQ10","Escáner de navegación frontal",cilindro((151,0,215),20,47),
      "Conjunto","grafito","Envolvente 40×47; selección por rango y campo",0.16)
    for i,y in enumerate((-35,35),1):
        p(f"EQ11{i}","Cámara estereoscópica y lente",caja((135,y-10,226),(30,20,19)),
          "Conjunto","azul","Reserva y conector interno",0.085)
        p(f"EQ12{i}","Cuerpo de pasamuros trasero",cilindro((-183,y,154),7,7,X),
          "Conjunto","grafito","Conector M12, referencia de montaje",0.024)
    p("EQ13","Parada de emergencia exterior",cilindro((-143,95,212),15,26),
      "Conjunto","peligro","Parada de emergencia, envolvente y fijación",0.12)
    p("EQ14","Antena flexible y pasamuros",cilindro((-148,-104,212),4,89),
      "Conjunto","grafito","Reserva RF y cable posterior",0.036)
    for i,(x,y,z,l,w) in enumerate([
            (-169,-57,48,123,6),(-169,51,48,123,6),
            (-71,-116,49,67,57),(-71,-116,92,67,57),
            (-71,59,52,67,57),(-71,59,102,67,57),
            (94,29,55,72,89),(94,29,128,72,89),(94,-116,56,72,84)],1):
        if i>2:
            p(f"BT{i:02}","Bandeja desmontable de soporte",caja((x,y,z),(l,w,2)),
              "Al 6061-T6","metal","Chapa plegada y roscada")
        base_z={1:38,2:38,3:38,4:51,5:38,6:54,7:38,8:57,9:38}[i]
        for j,x0 in enumerate((x+5,x+l-10),1):
            p(f"BS{i:02}{j}","Separador de bandeja hacia bastidor",caja((x0,y,base_z),(5,3,z-base_z)),
              "Al 6061-T6","acero","Separador roscado")
    p("CA01","Bandeja pasacables de potencia",caja((-29,-25,145),(194,17,11)),
      "PA66","peligro","Bandeja con radio de curvatura reservado",0.072)
    p("CA02","Canal separado de datos",caja((-29,8,147),(194,17,10)),
      "PA66","azul","Bandeja de baja potencia",0.058)


def pivotes_oruga():
    """Polígono de cadena con paso constante y medio engrane en cada extremo."""
    return [V(*p) for p in (
        [(-C+i*P,0,ALTURA_EJE-RADIO) for i in range(RECTOS)] +
        [(C+RADIO*cos(-pi/2+2*pi*i/N),0,ALTURA_EJE+RADIO*sin(-pi/2+2*pi*i/N))
         for i in range(N//2)] +
        [(C-i*P,0,ALTURA_EJE+RADIO) for i in range(RECTOS)] +
        [(-C+RADIO*cos(pi/2+2*pi*i/N),0,ALTURA_EJE+RADIO*sin(pi/2+2*pi*i/N))
         for i in range(N//2)])]


def eslabon():
    """Zapatas con articulación de orejetas interdigitadas y pernos reemplazables."""
    placa=caja((-4.1,-36,0),(8.2,72,4))
    railes=[caja((-4.1,y,-4.65),(8.2,8,4.65)) for y in (-16,8)]
    for signo,bordes in [(-1,[(-35,-29),(-16,-11),(-3,3),(11,16),(29,35)]),
                         (1,[(-28,-25),(-10,-4),(4,10),(25,28)])]:
        x=signo*P/2
        orejetas=[]
        for a,b in bordes:
            orejetas.append(cilindro((x,a,0),4.45,b-a,Y))
            v0=x if signo<0 else 3.6
            orejetas.append(caja((v0,a,-0.6),(P/2-3.6,b-a,3.5)))
        placa=placa.fuse(orejetas)
    zapata=placa.fuse(railes).removeSplitter()
    zapata=zapata.cut([cilindro((x,-36,0),2.9,72,Y) for x in (-P/2,P/2)])
    goma=caja((-6.2,-34,4),(12.4,68,4))
    ranuras=[caja((-7,y,7),(14,2,2)) for y in (-21,0,20)]
    goma=goma.cut(ranuras).cut(zapata)
    pin=cilindro((-P/2,-36,0),2.8,72,Y)
    return zapata,goma,pin


def piñon(centro,y,grosor):
    """Disco dentado 20T con alojamiento cilíndrico para cada pasador."""
    puntos=[]
    for i in range(N):
        theta=-pi/2+2*pi*i/N
        for delta,r in [(-.42,RADIO*cos(pi/N)-0.35),(-.24,RADIO*cos(pi/N)-0.35),
                        (0,RADIO-3.5),(.24,RADIO*cos(pi/N)-0.35),(.42,RADIO*cos(pi/N)-0.35)]:
            giro=theta+delta*2*pi/N
            puntos.append(V(centro+r*cos(giro), y, ALTURA_EJE+r*sin(giro)))
    forma=Part.Face(Part.makePolygon([*puntos,puntos[0]])).extrude(Y*grosor)
    centros=[(centro+RADIO*cos(-pi/2+2*pi*i/N),y,
              ALTURA_EJE+RADIO*sin(-pi/2+2*pi*i/N)) for i in range(N)]
    return perforar(forma,centros,3.2,grosor,Y).cut(cilindro((centro,y,ALTURA_EJE),11,grosor,Y))


def construir_oruga(m,lado,signo):
    grupo="Oruga"+lado
    m.grupo(grupo,"Módulo de oruga "+("izquierdo" if signo>0 else "derecho"),"Base",(0,signo*GY,0))
    p=lambda *a,**k:m.pieza(grupo,*a,**k)

    def corte(axial, grosor):
        return axial if signo>0 else -axial-grosor

    interior=corte(-35,6)
    extremo=corte(28,6)
    motor_y=corte(-90.25,50.25)
    p("TG01"+lado,"Motorreductor interno AK70-10",anillo((-C,motor_y,ALTURA_EJE),44.5,12,50.25,Y),
      "Conjunto","grafito","24 V, 10:1; cuerpo según fabricante",0.521)
    p("TG16"+lado,"Conector trasero de motorreductor",caja((-136,corte(-104.25,14),77),(20,14,12)),
      "Conjunto","cable","Envolvente de conector CAN y potencia",0.021)
    m.reserva("11"+lado,"Salida de cables de tracción "+lado,(-144,corte(-118,28),72),(36,28,24),
      "Desconectar el arnés antes de extraer el motor","TG16"+lado,grupo)
    p("TG02"+lado,"Eje estriado nominal y cubo motriz",cilindro((-C,corte(-90.25,124.25),ALTURA_EJE),11,124.25,Y),
      "Acero","acero","Torneado con alojamiento de acople")
    for i,y in enumerate((-24,19),1):
        p(f"TG03{lado}{i}","Disco dentado motriz 20T",piñon(-C,y,5),"Acero","metal","Corte y fresado")
        p(f"TG04{lado}{i}","Rueda guía delantera con pestaña",anillo((C,y,ALTURA_EJE),RADIO-4.8,10,5,Y),
          "Al 6061-T6","metal","Torneado")
    p("TG05"+lado,"Eje de rueda guía",cilindro((C,-34,ALTURA_EJE),10,68,Y),
      "Acero","acero","Torneado")
    for i,y in enumerate((interior,extremo),1):
        soporte=caja((-143,y,43),(287,6,39))
        slot=caja((C-10.5,y,ALTURA_EJE-10.5),(25,6,21))
        soporte=soporte.cut(slot).cut(cilindro((-C,y,ALTURA_EJE),11,6,Y))
        p(f"TG06{lado}{i}","Placa portaejes con ranura de tensado",soporte,
          "Al 6061-T6","naranja","Corte CNC y fresado de guía")
        # Corredera y tornillo se apoyan por fuera de la placa.
        y2=(y-4 if y>0 else y+6)
        deslizante=caja((C-13,y2,ALTURA_EJE-12),(24,4,39)).cut(cilindro((C,y2,ALTURA_EJE),10,4,Y))
        deslizante=deslizante.fuse(caja((C-6,min(y,y2),85),(17,10,11))).removeSplitter()
        tensor_y=-32 if y<0 else 32
        p(f"TG07{lado}{i}","Patín del eje tensor",deslizante,"Acero","acero","Fresado")
        tornillo=cilindro((C+11,tensor_y,90),2.6,17,X).fuse(
                 hexagonal((C+28,tensor_y,90),4.5,4,X))
        p(f"TG08{lado}{i}","Tornillo micrométrico de tensado",tornillo,"Acero","metal","M5 con contratuerca")
        tope=caja((C+21,y,82),(7,6,15)).cut(cilindro((C+21,tensor_y,90),2.7,7,X))
        p(f"TG15{lado}{i}","Anclaje exterior del tornillo tensor",tope,
          "Acero","acero","Mecanizado y soldadura de soporte")
    for i,x in enumerate((-63,-21,21,63),1):
        p(f"TG09{lado}{i}","Eje de rodillo de apoyo",cilindro((x,-33,32.65),6,66,Y),
          "Acero","acero","Eje con casquillos")
        for j,y in enumerate((-16,8),1):
            p(f"TG10{lado}{i}{j}","Rodillo de apoyo con banda",anillo((x,y,32.65),20,6,8,Y),
              "Al 6061-T6","grafito","Torneado con aro elastomérico")
        for j,y in enumerate((interior,extremo),1):
            brazo=caja((x-8,y,32.65),(16,6,10.35)).cut(cilindro((x,y,32.65),6,6,Y))
            p(f"TG11{lado}{i}{j}","Soporte corto de rodillo",brazo,"Al 6061-T6","acero","Fresado")
    p("TG12"+lado,"Guardabarros desmontable de oruga",caja((-106,-35,139),(212,70,3)),
      "Al 6061-T6","naranja","Chapa plegada, acceso a piñón y tensor",retirable=True)
    for i,x in enumerate((-86,80),1):
        y=corte(-36,16)
        p(f"TG13{lado}{i}","Brida superior de guardabarros",caja((x,y,132),(20,16,7)),
          "Al 6061-T6","grafito","Soporte desmontable",retirable=True)
        y=corte(-36,1)
        p(f"TG14{lado}{i}","Distanciador de la placa portaejes",caja((x,y,65),(16,1,13)),
          "Al 6061-T6","metal","Junta estructural atornillada")
    pivotes=pivotes_oruga()
    formas=eslabon()
    for i,(a,b) in enumerate(pairwise([*pivotes,pivotes[0]]),1):
        tangente=(b-a).normalize()
        ajuste=app.Placement((a+b)*0.5,app.Rotation(tangente,-Y,tangente.cross(-Y),"XYZ"))
        for forma,(prefijo,titulo,material,color) in zip(formas,[
             ("EL","Zapata articulada con orejetas","Al 6061-T6","acero"),
             ("PA","Almohadilla de tracción ranurada","Poliuretano","grafito"),
             ("PE","Pasador del eslabón","Acero","metal")]):
            copia=forma.copy()
            copia.Placement=ajuste*copia.Placement
            p(f"{prefijo}{lado}{i:02}",titulo,copia,material,color,"Mecanizado o moldeo según pieza",familia=prefijo)


def construir_brazo(m, pinza=None):
    ancho1,ancho2=44,40
    y1,y2=-45,38
    p=lambda *a,**k:m.pieza("Giro",*a,**k)
    p("AR01","Salida interna del giro con centro hueco",anillo((0,0,0),35,14,8),
      "Acero","metal","Brida de salida y paso de cables")
    p("AR02","Plato móvil de la horquilla",perforar(cilindro((0,0,8),52,9),
       patron(0,0,42,8,8),3,9),"Al 6061-T6","acero","Fresado y torneado")
    apoyo=HZ-VERTICAL_GIRO
    for i,y in enumerate((-78,55),1):
        forma=caja((-34,y,17),(68,9,apoyo+34-17))
        forma=forma.cut(cilindro((0,y,apoyo),18,9,Y))
        p(f"AR03{i}","Horquilla de hombro con alojamiento",forma,"Al 6061-T6","naranja","Fresado")
    p("AR04","Travesaño bajo la horquilla",caja((-33,-78,17),(66,142,9)).cut(cilindro((0,0,17),11,9)),
      "Al 6061-T6","acero","Fresado")
    # Separación del travesaño respecto de las dos placas para evitar doble cómputo.
    m.doc.AR04.Shape=m.doc.AR04.Shape.cut(m.doc.AR031.Shape).cut(m.doc.AR032.Shape)
    p("AR05","Módulo planetario AK80-64 de hombro",anillo((0,-139.9,apoyo),49,15,61.9,Y),
      "Conjunto","grafito","Ø98 × 61,9; referencias de salida y registro",0.850)
    p("AR26","Conector lateral de hombro",caja((-9,-153.9,apoyo-7),(18,14,14)),
      "Conjunto","cable","Potencia, bus y retención de cable",0.022)
    m.reserva("12","J2, motor, conector y cola de cable",(-51,-169,apoyo-51),(102,92,102),
      "-Y; desconectar por el costado","AR05 AR26","Giro")
    p("AR06","Cartucho de hombro lado libre",anillo((0,55,apoyo),18,10,9,Y),
      "Acero","metal","Aro exterior de rodamiento")

    p=lambda *a,**k:m.pieza("Hombro",*a,**k)
    p("AR07","Eje de hombro escalonado",cilindro((0,-78,0),10,142,Y),"Acero","metal","Torneado")
    p("AR08","Cubo de primer eslabón",anillo((0,y1-ancho1/2,0),34,10,ancho1,Y),
      "Al 6061-T6","acero","Torneado y chaveta")
    p("AR09","Terminal triangulado proximal",caja((25,y1-ancho1/2,-23),(24,ancho1,46)).cut(
      cilindro((0,y1-ancho1/2,0),34,ancho1,Y)),"Al 6061-T6","naranja","Fresado")
    p("AR10","Brazo con conducto interior 44×56×3",pieza_cuadrada_hueca((49,y1-ancho1/2,-28),
      (L1-101,ancho1,56),3),"Al 6061-T6","naranja","Corte y desbarbado")
    p("CA03","Paso interior de arnés del brazo",cilindro((58,y1,0),4,L1-120,X),
      "Conjunto","cable","Arnés flexible en canal inferior",0.055)
    terminal=caja((L1-52,y1-ancho1/2,-27),(46,ancho1,54))
    motor=anillo((L1,-97.45,0),49,11,61.7,Y)
    p("AR11","Terminal y soporte del módulo de codo",terminal.cut(motor)
      .cut(cilindro((L1,-86,0),11,130,Y)),"Al 6061-T6","acero","Fresado y refuerzo")
    p("AR12","Módulo de codo AK10-9 V2.0",motor,"Conjunto","grafito","Ø98 × 61,7 real de catálogo",0.960)
    p("AR27","Conector del codo con salida lateral",caja((L1-9,-111.45,-7),(18,14,14)),
      "Conjunto","cable","Arnés CAN y potencia",0.022)
    m.reserva("13","J3, motor, conector y holgura lateral",(L1-51,-127,-51),(102,92,102),
      "-Y desde el costado del codo","AR12 AR27","Hombro")

    p=lambda *a,**k:m.pieza("Codo",*a,**k)
    p("AR13","Árbol de codo",cilindro((0,-35.75,0),11,94,Y),"Acero","metal","Torneado")
    p("AR14","Tambor y cubo de segundo eslabón",anillo((0,y2-ancho2/2,0),29,11,ancho2,Y),
      "Al 6061-T6","acero","Torneado")
    p("AR15","Adaptador de eslabón desplazado",caja((19,y2-ancho2/2,-22),(27,ancho2,44)).cut(
      cilindro((0,y2-ancho2/2,0),29,ancho2,Y)),"Al 6061-T6","naranja","Fresado")
    p("AR16","Antebrazo con conducto interior 40×48×3",pieza_cuadrada_hueca((46,y2-ancho2/2,-24),
      (L2-100,ancho2,48),3),"Al 6061-T6","naranja","Corte y montaje")
    p("CA04","Paso interior de arnés del antebrazo",cilindro((58,y2,0),4,L2-130,X),
      "Conjunto","cable","Arnés flexible en canal inferior",0.047)
    p("AR17","Adaptador de salida con desplazamiento lateral",caja((L2-54,-22,-20),(11,80,40))
      .cut(cilindro((L2-54,0,0),8,11,X)),
      "Al 6061-T6","acero","Fresado con paso para cable")
    p("AR18","Módulo planetario longitudinal J4",anillo((L2-43,0,0),26.5,10,43,X),
      "Conjunto","grafito","AK45-10, 24 V; Ø53 × 43",0.260)
    p("AR28","Conector axial y guía del antebrazo",cilindro((L2-58,0,0),6,15,X),
      "Conjunto","cable","Acople axial en pasante Ø16",0.016)
    m.reserva("14","J4, módulo axial y salida por pasante",(L2-59,-28,-28),(59,56,56),
      "+X tras separar la horquilla","AR18 AR28","Codo")

    p=lambda *a,**k:m.pieza("Rollo",*a,**k)
    p("AR19","Adaptador de giro J4 con paso eléctrico",anillo((0,0,0),26,10,12,X),
      "Al 6061-T6","acero","Torneado")
    horquilla=caja((12,-33,-19),(D4-9,66,38))
    horquilla=horquilla.cut(caja((14,-28,-20),(D4+8,56,40)))
    motor=anillo((D4,-76,0),26.5,9,43,Y)
    horquilla=horquilla.cut(cilindro((D4,-34,0),9,68,Y))
    p("AR20","Horquilla abierta de inclinación J5",horquilla,"Al 6061-T6","naranja","Fresado")
    p("AR21","Módulo transversal de muñeca J5",motor,
      "Conjunto","grafito","AK45-10; envolvente y salida",0.26)
    p("AR29","Conector de motor transversal de muñeca",caja((D4-7,-88,-6),(14,12,12)),
      "Conjunto","cable","Salida hacia lazo flexible",0.014)
    m.reserva("15","J5, unidad transversal y conexión",(D4-28,-102,-28),(56,69,56),
      "-Y tras retirar la sujeción","AR21 AR29","Rollo")

    p=lambda *a,**k:m.pieza("Inclinacion",*a,**k)
    p("AR22","Eje transversal de muñeca",cilindro((0,-33,0),9,66,Y),"Acero","metal","Torneado")
    p("AR23","Cubo de unión a actuar J6",anillo((0,-16,0),15,9,32,Y)
      .cut(cilindro((10,0,0),6,5,X)),
      "Al 6061-T6","acero","Torneado pasante")
    caja_motor=caja((8,-17,-18),(D5-45,34,36)).cut(cilindro((0,-16,0),15,32,Y))
    caja_motor=caja_motor.cut(cilindro((0,-33,0),9,66,Y))
    caja_motor=caja_motor.cut(cilindro((10,0,0),6,3,X))
    p("AR24","Núcleo de adaptación de muñeca",caja_motor,
      "Al 6061-T6","acero","Fresado con vano")
    cuerpo=anillo((D5-37,0,0),26.5,8,37,X).cut(cilindro((0,-16,0),15,32,Y))
    p("AR25","Módulo de brida J6",cuerpo,"Conjunto","grafito","AK40-10; 24 V, salida de herramienta",0.185)
    p("AR30","Acople eléctrico interior de J6",cilindro((10,0,0),5,3,X),
      "Conjunto","cable","Conector integrado en la adaptación",0.010)
    m.reserva("16","J6, módulo y acople en la brida",(9,-28,-28),(41,56,56),
      "+X con herramienta separada","AR25 AR30","Inclinacion")
    (pinza or construir_pinza)(m)


def construir_pinza(m):
    p=lambda *a,**k:m.pieza("Brida",*a,**k)
    cara=anillo((0,0,0),25,8,8,X)
    cara=perforar(cara,[(0,x,y) for x,y,_ in patron(0,0,18,0,4)],2.5,8,X)
    p("PI01","Brida de herramienta con piloto y cuatro fijaciones",cara,
      "Acero","metal","Torneado y taladrado")
    p("PI02","Cuerpo hueco del motor de pinza",cavidad_chapa((8,-43,-20),(29,86,40),2),
      "Al 6061-T6","grafito","Carcasa de actuador con acceso",0.09)
    p("PI03","Motor de pinza y accionamiento cónico",cilindro((12,0,0),14,22,X),
      "Conjunto","azul","Envolvente del motor y reductor de pinza",0.105)
    p("PI10","Conector interior del motor de pinza",caja((19,14,-6),(10,11,12)),
      "Conjunto","cable","Salida de potencia y sensores de fin de carrera",0.012)
    m.reserva("17","Motor, conector y banda de servicio de la pinza",(10,-39,-17),(25,78,34),
      "+X retirando el soporte de guías","PI03 PI10","Brida")
    p("PI09","Puente rígido de guías de la pinza",caja((37,-82,17),(12,164,4)),
      "Al 6061-T6","acero","Fresado y atornillado")
    for i,y in enumerate((-82,77),1):
        soporte=caja((37,y,-17),(12,5,34))
        paso=[(44,y,z) for z in (-11,0,11)]
        soporte=perforar(soporte,paso,3.3,5,Y)
        p(f"PI04{i}","Soporte terminal de guías y husillo",soporte,"Al 6061-T6","acero","Fresado")
    for i,z in enumerate((-11,0,11),1):
        p(f"PI05{i}","Husillo opuesto" if z==0 else "Guía rectificada",
          cilindro((44,-82,z),3.2 if z==0 else 3,164,Y),
          "Acero","metal","Rosca bidireccional en el husillo; guías lisas")
    for i,s in enumerate((-1,1),1):
        nombre=f"Dedo{i}"
        m.grupo(nombre,f"Mordaza {i} · corredera lateral","Brida")
        m.grupos[nombre].setExpression("Placement.Base.y",f"{s} * Parametros.LuzPinza / 2")
        yl=-9 if s>0 else -8
        carro=caja((37,yl,-16),(12,17,32))
        carro=perforar(carro,[(44,yl,z) for z in (-11,0,11)],3.35,17,Y)
        m.pieza(nombre,f"PI06{i}","Corredera de husillo y casquillos",carro,
                "Al 6061-T6","acero","Fresado y escariado")
        lateral=3 if s>0 else -10
        m.pieza(nombre,f"PI07{i}","Dedo mecanizado acodado",caja((49,lateral,-9),(TCP+23-49,7,18)),
                "Al 6061-T6","naranja","Fresado")
        m.pieza(nombre,f"PI08{i}","Almohadilla de agarre",caja((TCP-19,0 if s>0 else -3,-9),(41,3,18)),
                "NBR","grafito","Corte y adhesivo")
    m.grupo("Carga","Bloque inerte de la misión","Brida",(TCP,0,0))
    m.pieza("Carga","Pieza","Bloque de 120 × 80 × 60 mm",caja((-30,-60,-40),(60,120,80)),
             "PETG","arena","Referencia fija de la tarea",0.06)


def construir(pinza=None, revision=REV):
    m=Modelo(revision)
    m.grupo("Raiz",revision+" · conjunto completo")
    m.grupo("Base","Chasis, tracción y compartimentos","Raiz")
    m.grupo("Casco","Casco, bastidor, tapas y pedestal fijo","Base")
    m.grupo("Equipos","Batería, potencia, control y sensores","Base")
    m.grupo("Espacios","Volúmenes de reserva y acceso · ocultos","Base")
    cadena = [
        ("Giro","J1 · giro de pedestal","Raiz",(HX,0,VERTICAL_GIRO),(0,0,1),"AngBase"),
        ("Hombro","J2 · hombro","Giro",(0,0,HZ-VERTICAL_GIRO),(0,-1,0),"AngHombro"),
        ("Codo","J3 · codo","Hombro",(L1,0,0),(0,-1,0),"AngCodo"),
        ("Rollo","J4 · giro axial de antebrazo","Codo",(L2,0,0),(1,0,0),"AngRollo"),
        ("Inclinacion","J5 · inclinación de muñeca","Rollo",(D4,0,0),(0,-1,0),"AngInclinacion"),
        ("Brida","J6 · giro de brida","Inclinacion",(D5,0,0),(1,0,0),"AngBrida")
    ]
    for datos in cadena:
        m.grupo(*datos)
    construir_casco(m)
    for lado,signo in (("I",1),("D",-1)):
        construir_oruga(m,lado,signo)
    construir_brazo(m,pinza)
    m.doc.recompute()
    return m,cadena


def masa_inercia(forma,fila):
    volumen=forma.Volume
    masa=fila.masa_nominal
    if masa is None:
        masa=CONFIG["materiales_kg_m3"][fila.objeto.MaterialNominal]*volumen*1e-9
    if len(forma.Solids)==1:
        solido=forma.Solids[0]
        com=vector(solido.CenterOfMass)
        tensor=matriz_3(solido.MatrixOfInertia)
        return masa,[v/1000 for v in com],[[v*masa/volumen*1e-6 for v in fila] for fila in tensor]
    partes=[]
    for solido in forma.Solids:
        parte=solido.Volume
        com=[v/1000 for v in vector(solido.CenterOfMass)]
        tensor=[[v*masa/volumen*1e-6 for v in linea] for linea in matriz_3(solido.MatrixOfInertia)]
        partes.append((masa*parte/volumen,com,tensor))
    g=agrupar(partes)
    return g["masa"],g["com"],g["inercia"]


def exportar_propiedades(m,cadena,salida):
    grupos={"Casco":"Base","Equipos":"Base","OrugaI":"Base","OrugaD":"Base","Dedo1":"Brida","Dedo2":"Brida"}
    if m.revision.endswith(("R05","R06","R07")):
        grupos.update(ApoyoI="Base",ApoyoD="Base")
    nombres=["Base",*[g[0] for g in cadena],"Carga"]
    cuerpos={n:[] for n in nombres}
    globales={k:g.getGlobalPlacement() for k,g in m.grupos.items()}
    filas=[]
    numero_solidos=0
    serie=m.revision[-3:].lower()
    for fila in m.items:
        obj=fila.objeto
        forma=obj.Shape.copy()
        cantidad=len(forma.Solids)
        multisolido= (fila.familia=="CAD oficial" or obj.Name in getattr(m,"permitir_multisolidos",()))
        if not forma.isValid() or not (cantidad==1 or cantidad>1 and multisolido):
            raise ValueError(f"{obj.Name} no tiene la geometría prevista: {cantidad} sólidos")
        numero_solidos+=cantidad
        n=grupos.get(fila.grupo,fila.grupo)
        forma.Placement=globales[n].inverse()*globales[fila.grupo]*forma.Placement
        propiedades=masa_inercia(forma,fila)
        cuerpos[n].append(propiedades)
        filas.append([obj.Name,obj.Label.split(" · ",1)[1],fila.grupo,fila.familia,obj.MaterialNominal,
                      f"{propiedades[0]:.7f}",f"{forma.Volume:.4f}",obj.Proceso])
    with (salida/f"bom_{serie}.csv").open("w",encoding="utf-8",newline="") as f:
        csv.writer(f).writerows([["id","componente","grupo","familia","material","masa_kg",
          "volumen_mm3","fabricacion_o_referencia"],*filas])
    with (salida/"espacios_y_accesos.csv").open("w",encoding="utf-8",newline="") as f:
        w=csv.writer(f)
        w.writerow(["id","sistema","origen_mm","dimensiones_mm","acceso","equipos","marco"])
        for z in m.reservas:
            w.writerow(list(z.values()))
    datos=dict(revision=m.revision, configuracion_sha256=HUELLA_CONFIG, unidades="SI", partes=len(filas), solidos=numero_solidos,
        juntas=[dict(nombre=nombre,desplazamiento_m=[v/1000 for v in avance],eje=eje)
                for nombre,_,_,avance,eje,_ in cadena],
        cuerpos={g:agrupar(cuerpos[g]) for g in nombres}, tcp_m=TCP/1000,
        ejes_oruga=dict(radio_m=RADIO/1000,entre_centros_m=2*C/1000,via_m=2*GY/1000,
                       eslabones_por_oruga=G["eslabones_por_oruga"],paso_m=P/1000),
        reservas=m.reservas, conteo=Counter(fila.familia for fila in m.items),
        carga_relativa_m=[TCP/1000,0,0])
    if m.revision.endswith(("R05","R06","R07")):
        # Las piezas abatibles pertenecen al chasis, pero su centro cambia
        # al pasar de la estiba al apoyo de mesa.
        m.hoja.set(m.celdas["ApoyosDesplegados"],"1")
        m.doc.recompute()
        posiciones=[(fila,m.grupos[fila.grupo].getGlobalPlacement()) for fila in m.items
                    if grupos.get(fila.grupo)=="Base"]
        base=m.grupos["Base"].getGlobalPlacement().inverse()
        aportes=[]
        for fila,marco in posiciones:
            forma=fila.objeto.Shape.copy()
            forma.Placement=base*marco*forma.Placement
            aportes.append(masa_inercia(forma,fila))
        datos["base_apoyos_desplegados"]=agrupar(aportes)
        m.hoja.set(m.celdas["ApoyosDesplegados"],"0")
        m.doc.recompute()
    guardar_json(salida/f"propiedades_{serie}.json",datos)


def exportar_step(m,archivo):
    doc=app.newDocument("Intercambio")
    raiz=doc.addObject("App::Part","AETHER")
    raiz.Label=m.revision
    grupos={}
    formas=m.formas()
    for fila in m.items:
        if fila.grupo not in grupos:
            sub=doc.addObject("App::Part",fila.grupo)
            sub.Label=m.grupos[fila.grupo].Label
            raiz.addObject(sub)
            grupos[fila.grupo]=sub
        obj=doc.addObject("Part::Feature",fila.objeto.Name)
        obj.Label=fila.objeto.Label
        obj.Shape=formas[obj.Name]
        grupos[fila.grupo].addObject(obj)
    doc.recompute()
    Import.export([raiz],str(archivo))
    app.closeDocument(doc.Name)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--salida",type=Path,default=ROOT/"build/redisenio")
    args=p.parse_args()
    salida=args.salida.resolve()
    salida.mkdir(parents=True,exist_ok=True)
    modelo,cadena=construir()
    exportar_propiedades(modelo,cadena,salida)
    app.ParamGet("User parameter:BaseApp/Preferences/Document").SetInt("CountBackupFiles",0)
    modelo.doc.saveAs(str(salida/"AETHER-R02.FCStd"))
    exportar_step(modelo,salida/"AETHER-R02-estiba.step")
    print(f"{REV}: {len(modelo.items)} sólidos y {len(modelo.reservas)} espacios reservados.")
    app.closeDocument(modelo.doc.Name)


if __name__=="__main__":
    main()
