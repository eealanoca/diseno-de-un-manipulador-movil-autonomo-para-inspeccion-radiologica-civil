"""Láminas de integración mecánica de la revisión R03."""

import argparse
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))

from cad.orugas6r.planos_r03 import PlanoR03


def redactar(salida):
    p=PlanoR03(salida/"laminas_actuadores_r03.pdf")
    p.hoja(1,"Tracción y giro de pedestal","Acoplamiento coaxial y apoyos independientes")
    p.imagen(salida/"R03-traccion.png",18,54,220,195)
    p.tabla(244,224,(63,85),[
        ("Referencia","Interfaz nominal"),
        ("Motor de oruga","AK70-10 · 24 V · 10:1"),
        ("Salida frontal","Seis M3 en círculo Ø25"),
        ("Árbol escalonado","Ø20 en asientos · Ø22 en piñones"),
        ("Piñones","Chaveta 3 × 5 por disco"),
        ("Rodamiento","6004-2Z · Ø20/42 × 12"),
        ("Pedestal","RA 7008 · Ø70/86 × 8"),
    ])
    p.notas(244,139,"Montaje de la transmisión",[
        "Regular la posición del eje tensor antes de cerrar el guardabarros.",
        "El registro desmontable permite retirar el motor hacia el costado.",
        "Verificar las cotas de rosca y las caras de asiento del proveedor.",
    ])
    p.c.showPage()

    p.hoja(2,"Accionamientos del brazo","Soportes, bridas y piezas de retención")
    p.imagen(salida/"R03-hombro.png",16,55,208,200)
    p.tabla(226,224,(28,66,74),[
        ("Junta","Motor comercial","Acoplamiento y apoyo"),
        ("J1","AK70-10","Brida, cojinete cruzado y retén"),
        ("J2","AK80-64","Eje chaveteado y apoyo contralateral"),
        ("J3","AK10-9 V2.0","Brida registrada, eje y tuerca"),
        ("J4","AK45-10","Disco coaxial y paso de conector"),
        ("J5","AK45-10","Eje transversal y apoyo opuesto"),
        ("J6","AK40-10","Brida registrada con tres M2,5"),
    ])
    p.notas(226,143,"Lectura del subconjunto",[
        "El CAD nativo muestra la corona motriz de hombro y el apoyo separado.",
        "El montaje distingue piezas fijas, rotativas y fijaciones de servicio.",
        "Los perfiles de las roscas y las pistas tienen representación nominal.",
    ])
    p.c.showPage()

    p.hoja(3,"Efector y transmisión de la pinza","Sólidos de la pinza con la guarda retirada")
    p.imagen(salida/"R03-pinza.png",19,89,211,163)
    proyeccion=json.loads((salida/"proyeccion_correa_r03.json").read_text())
    p.vista(proyeccion,66,49,.50,lambda u,v:(v,-u),"Correa y poleas · proyección del CAD")
    p.tabla(237,226,(65,83),[
        ("Elemento","Especificación de integración"),
        ("Motorreductor","Pololu 5703 · 24 V · 20,4:1"),
        ("Correa","Paso 2 · ancho 6 · lazo 90"),
        ("Poleas","16/24 dientes · reducción 1,5"),
        ("Husillo opuesto","TR8 × 1,5 · mano derecha/izquierda"),
        ("Guías","Dos Ø6 · casquillos de bronce"),
        ("Ajuste del motor","Placa ranurada ±1,25"),
        ("Cara de contacto","Inoxidable 316L, texturada y atornillada"),
    ])
    p.notas(237,138,"Montaje y servicio",[
        "Retirar la guarda para acceder a poleas, corredera y tornillos.",
        "La luz entre pastillas es de 120 mm cerrada y 130 mm abierta.",
        "Verificar pretensión y fuerza de retención con componentes reales.",
    ])
    p.c.showPage()
    p.c.save()


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    redactar(p.parse_args().salida)
