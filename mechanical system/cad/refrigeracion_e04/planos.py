"""Compone las vistas extraídas de FreeCAD en cinco láminas A3."""
import argparse
import json
from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"orugas6r"))
from planos_r07 import Plano, TINTA

CFG=json.loads((HERE/"configuracion.json").read_text())
TOTAL=5


def notas(plan, datos):
    plan.franja(71,"MATERIALES, INTERFACES Y COTAS FUNCIONALES")
    for i,line in enumerate(datos):
        plan.ajustar(20,62-6*i,line,381,9.3,False,TINTA)


def hoja(plan, n, cod, title, items, info):
    plan.hoja_datos(n,TOTAL,cod,title,"Montaje térmico E04","Indicadas",tomo="GABINETE / REFRIGERACIÓN")
    for name, data, scale in items:
        plan.vista_datos(name,data,scale)
    notas(plan,info)
    plan.c.showPage()


def generar(out):
    proj=json.loads((out/"proyecciones_e04.json").read_text())
    p=Plano(str(out/"planos_termicos_e04.pdf"),CFG["revision"],"01-12-2026")
    m=proj["Modulo"]
    hoja(p,1,"E04-MO-01","Montaje frontal de refrigeración",
         [(n,m[n],2) for n in ("alzado","lateral","planta","isometrica")],
         ["Gabinete a −X. Aire exterior de −Y a +Y. U1 y PC01 se retiran hacia el interior del gabinete.",
          "TH04 cartucho de Al 6061-T6. Dos PH01 de 0,25 mm y HBL210 exterior con aletas paralelas a Y.",
          "FV01 Sanyo Denki 9GA0424P3G001. HBL210 con 4 × Ø3,30 sobre 50,80 × 48,20. Mantener libre la aspiración.",
          f"Datum de conjunto en X=174, Y=0, Z={CFG['centro_mm'][2]} mm. Plano de sellado X=174 mm."])
    m=proj["TH04"]
    hoja(p,2,"E04-ME-TH04","Cartucho conductor y sellado de mamparo",
         [(n,m[n],2) for n in ("alzado","lateral","planta","isometrica")],
         ["TH04 Al 6061-T6. Bruto nominal 13 × 90 × 78. Rebaje 64 × 62 desde la cara de gabinete, fondo 9.",
          "Espesor de transmisión térmica 4. Patrón exterior 4 × Ø4,40 sobre 83 × 69, centrado en Y/Z.",
          "Patrón U1/HBL210 de paso 4 × Ø3,30 sobre 50,80 × 48,26. Cuatro M3×12 con arandela de sellado.",
          "Ranura TH05 de 0,65 mm. Contornos rectangulares 68,80 × 66,20 y 64,80 × 62,20. Tolerancias por definir."])
    m=proj["TH06"]
    hoja(p,3,"E04-ME-TH06","Conducto exterior y brida de ventilador",
         [("alzado",m["alzado"],2),("planta",m["planta"],2),
          ("lateral",proj["TH07"]["lateral"],1),("isometrica",m["isometrica"],2)],
         ["TH06 y TH07 Al 5052-H32. Espesor general 1,50. TH07 41,60 × 41,60, garganta Ø38.",
          "Paso interior de 38 × 38 en la descarga del ventilador. Transición recta de 18,65 en Y.",
          "Sección sobre aletas 58 × 19. Luz nominal de punta 1,00. Salida en Y=49 respecto al datum.",
          "Brida TH07 en el lado de aspiración, 4 × Ø3,60 a 32 × 32. Comprobar el sentido de FV01 hacia +Y."])
    m=proj["CH06"]
    hoja(p,4,"E04-ME-CH06","Mamparo delantero y soporte del ventilador",
         [("alzado",m["alzado"],3),("lateral",m["lateral"],3),
          ("planta",proj["TH10"]["planta"],2),("isometrica",m["isometrica"],5)],
         ["CH06 Al 6061-T6, 4 × 268 × 170. Contorno y puntos previos de sensores de la revisión E02.",
          "Ventana centrada en Y=0, Z=99. Dimensión 64 × 62. Cuatro pasos Ø4,40 en Y=±41,50 y Z=99±34,50.",
          "TH10 soporte inferior de Al 6061-T6, 2,50 de espesor en ala de apoyo. No bloquea la garganta.",
          "Separar el trabajo del cartucho de las fijaciones existentes de LiDAR, cámara y estabilizadores."])
    g,h=proj["TH08"],proj["TH09"]
    hoja(p,5,"E04-ME-TH08","Protecciones desmontables de entrada y salida",
         [("alzado",g["alzado"],1),("planta",h["planta"],2),
          ("lateral",g["lateral"],1),("isometrica",h["isometrica"],2)],
         ["TH08 rejilla de entrada de alambre inoxidable Ø1,30. Aros de diámetros 12, 22, 32 y 38.",
          "Cuatro orejas TH08 sobre patrón 32 × 32. Tornillos M3 de ventilador atraviesan el conjunto.",
          "TH09 marco de salida 61 × 22, abertura de 58 × 19. Barrotes Ø1,30 a paso 6.",
          "Dibujos de integración nominal. Inspeccionar protección al contacto, vibración y acceso con el prototipo."])
    p.c.save()


if __name__=="__main__":
    q=argparse.ArgumentParser()
    q.add_argument("salida",type=Path)
    generar(q.parse_args().salida)
