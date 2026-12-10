"""Láminas A3 de montaje, orugas, compartimentos y sistema 6R."""

import argparse
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))

from reportlab.lib import colors
from reportlab.lib.units import mm
from cad.fase7.planos import Planos


class Expediente(Planos):
    def hoja(self,pagina,titulo,subtitulo):
        self.c.setStrokeColor(colors.HexColor("#b1b8bc"))
        self.c.setLineWidth(.6)
        self.c.rect(11*mm,11*mm,398*mm,275*mm)
        self.c.setFillColor(colors.HexColor("#fff0e3"))
        self.c.rect(11*mm,255*mm,398*mm,31*mm,fill=1,stroke=0)
        self.texto(21,276,"AETHER   /   EXPEDIENTE MECÁNICO",10,True,colors.HexColor("#ab4614"))
        self.texto(20,264,titulo,22,True)
        self.texto(258,272,subtitulo,9)
        self.linea(11,255,409,255)
        self.linea(11,33,409,33)
        self.linea(302,11,302,33)
        self.texto(21,23,"AETHER-M07-R02   ·   LÁMINA DE DISEÑO",10,True)
        self.texto(21,16,"Cotas en milímetros. Vistas obtenidas del CAD. Prevalecen los valores escritos.",8.5)
        self.texto(312,23,f"LÁMINA {pagina} / 04    ·    A3 APAISADO",10,True)
        self.texto(312,16,"30 NOV 2026   /   REVISIÓN 02",8.5)

    def imagen(self,path,x,y,w,h):
        self.c.drawImage(str(path),x*mm,y*mm,w*mm,h*mm,preserveAspectRatio=True,anchor="c")


def crear(salida):
    p=Expediente(salida/"laminas_aether_r02.pdf")
    p.c.setTitle("AETHER-M07-R02 | Ensamblaje, orugas y compartimentos")
    p.hoja(1,"Ensamblaje y posturas de trabajo","Orugas articuladas y brazo serial 6R")
    p.imagen(salida/"R02-estiba.png",13,62,185,188)
    p.imagen(salida/"R02-agarre.png",184,62,217,188)
    p.texto(25,61,"A  Postura de estiba con bloque",11,True)
    p.texto(224,61,"B  Agarre en mesa con base inmóvil",11,True)
    p.texto(25,49,"Ancho de tracción 420  /  Vía entre centros 348  /  Radio de estiba se verifica con el CAD.",9)
    p.texto(224,49,"TCP a 700 del origen y 780 sobre el piso. Mesa a 750.",9)
    p.c.showPage()

    p.hoja(2,"Compartimentos y accesos","Montaje con tapas retiradas")
    p.imagen(salida/"R02-compartimentos.png",16,59,182,182)
    p.texto(29,65,"C  Planta del casco. Frente hacia la derecha.",10,True)
    p.tabla(204,230,(73,39,83),[
        ("Sistema","Reserva","Acceso de diseño"),
        ("Batería y BMS","132 × 116 × 88","Puerta trasera -X sobre correderas"),
        ("Protección, pre-carga y conversión","67 × 57 × 117","Bandeja superior +Z"),
        ("Control y distribución a ejes","67 × 57 × 115","Bandeja superior +Z"),
        ("Registro y comunicaciones","76 × 95 × 142","Mamparo frontal +X"),
        ("Instrumentación gamma","76 × 91 × 119","Mamparo frontal +X"),
        ("Arnés central","205 × 54 × 28","Canales separados de potencia y datos"),
        ("Percepción frontal","43 × 100 × 78","Soporte frontal desmontable"),
        ("Motor de tracción, por lado","92 × 60 × 93","Registro lateral con oruga desmontada"),
    ])
    p.notas(205,141,"Secuencia de servicio",[
       "La batería sale horizontalmente después de retirar su puerta.",
       "Las bandejas de potencia y de control se levantan con la tapa posterior retirada.",
       "Los equipos del frente se extraen horizontalmente al retirar el mamparo.",
       "Desconectar conectores, liberar fijaciones y seguir el sentido indicado.",
    ])
    p.c.showPage()

    p.hoja(3,"Módulo de tracción por orugas","Conjunto izquierdo sin guardabarros")
    p.imagen(salida/"R02-oruga.png",20,124,205,123)
    aristas=json.loads((salida/"proyeccion_oruga.json").read_text())
    p.vista(aristas,24,52,2,lambda u,v:(v,-u),"D  Lateral de la oruga",
            (("x",-126,126,-8,"252 entre centros"),))
    p.tabla(260,224,(66,72),[
      ("Componente","Valor nominal"),
      ("Eslabones por lado","48"),
      ("Paso entre pasadores","18"),
      ("Pasador / taladro de orejeta","Ø5,6 / Ø5,8"),
      ("Piñón doble","20 dientes, radio de paso 57,53"),
      ("Distancia entre centros","252"),
      ("Número de rodillos de apoyo","Cuatro pares coaxiales"),
      ("Guía delantera","Doble rueda y dos tensores M5"),
      ("Motorreductor por lado","AK70-10, Ø89 × 50,25"),
    ])
    p.notas(259,147,"Montaje e inspección",[
       "Verificar el sentido del eslabón y el asiento de los pasadores.",
       "Comprobar el paralelismo del tensor y el asiento del cartucho.",
       "Acceder al motor por su tapa lateral tras desmontar la oruga.",
       "El modelo representa el engrane en una posición indexada.",
    ])
    p.c.showPage()

    p.hoja(4,"Cadena 6R y referencias de integración","Ejes articulares y holguras de operación")
    p.imagen(salida/"R02-agarre.png",16,60,195,190)
    p.tabla(212,225,(43,44,101),[
        ("Eje", "Giro local","Integración mecánica"),
        ("J1","Sobre +Z","Pedestal, paso de cable y rodamiento"),
        ("J2","Sobre -Y","Horquilla, apoyo contralateral y módulo de hombro"),
        ("J3","Sobre -Y","Cubo, árbol y módulo de codo"),
        ("J4","Sobre +X","Rotación axial y paso de conector"),
        ("J5","Sobre -Y","Inclinación en horquilla abierta"),
        ("J6","Sobre +X","Salida a brida y conector interior"),
        ("Pinza","Dos correderas","Dos guías, husillo bidireccional y mordazas"),
    ])
    p.notas(212,157,"Cotas entre referencias consecutivas",[
        "Hombro a codo 430. Codo a J4 420. J4 a J5 88. J5 a J6 50.",
        "Brida a centro de la pieza 90. Separación de mordazas 120/130.",
        "La reserva de montaje y cables de cada módulo figura en el archivo nativo.",
        "Las interfaces propietarias deben comprobarse contra el plano del proveedor.",
    ])
    p.c.showPage()
    p.c.save()


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--salida",type=Path,default=ROOT/"build/redisenio")
    crear(p.parse_args().salida.resolve())
