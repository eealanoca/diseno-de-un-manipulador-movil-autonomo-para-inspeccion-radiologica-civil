"""Transmisiones de 48 N·m y apoyos del brazo AETHER-M07-R04."""

from pathlib import Path

from cad.fase7.ensamblaje import Part, V, Y, anillo, caja, cilindro
from cad.orugas6r.detalle_brazo import (
    DireccionAxial,
    HOMBRO,
    L1,
    atornillado,
    cartucho,
    circulo,
    colocar_oem,
    montar_brida,
    montar_hombro,
    montar_inclinacion,
    montar_rollo,
    servicio,
    tuerca_ranurada,
)


RADIO_EJE = 12.5
RADIO_RODAMIENTO = 23.5
ANCHO_RODAMIENTO = 12
RADIO_PISTA = (RADIO_EJE + RADIO_RODAMIENTO) / 2
RADIO_BOLA = ANCHO_RODAMIENTO * .21


def ranura_chaveta(y, longitud, tolerancia=0.):
    return caja((9.0-tolerancia, y-tolerancia, -4.0-tolerancia),
                (7.0 + 2*tolerancia, longitud + 2*tolerancia, 8.0 + 2*tolerancia))


def ajustar_chaveta(m, codigo, grupo, arbol, cubo, y, longitud):
    chaveta = ranura_chaveta(y, longitud)
    arbol.Shape = arbol.Shape.cut(chaveta)
    cubo.Shape = cubo.Shape.cut(ranura_chaveta(y, longitud, .10))
    existente = m.doc.getObject(codigo)
    proceso = "Chaveta 8×7 de acero con asientos mecanizados en árbol y cubo"
    if existente is None:
        m.pieza(grupo, codigo, "Chaveta paralela de transmisión", chaveta,
                "Acero", "metal", proceso, retirable=True)
        return
    existente.Shape = chaveta
    servicio(existente, "Chaveta paralela de transmisión", proceso)


def reforzar_hombro(m, proveedor):
    montar_hombro(m, proveedor)
    placa = m.doc.AR032
    placa.Shape = placa.Shape.cut(cilindro((0,55,HOMBRO),RADIO_RODAMIENTO,9,Y)).fuse(
        anillo((0,64,HOMBRO),27.5,RADIO_RODAMIENTO,3,Y)).removeSplitter()
    servicio(placa, "Horquilla contralateral de hombro reforzada",
             "Alojamiento mandrinado Ø47 y casquillo solidario; hombro de 12 mm")
    m.doc.AR06.Shape = anillo((0,55,HOMBRO),RADIO_RODAMIENTO,RADIO_PISTA+RADIO_BOLA,12,Y)
    servicio(m.doc.AR06, "Aro exterior 6005-2Z de apoyo del hombro",
             "SKF 6005-2Z, 25 × 47 × 12 mm, escudos metálicos")
    m.doc.AB2I.Shape = anillo((0,55,0),RADIO_PISTA-RADIO_BOLA,RADIO_EJE,12,Y)
    servicio(m.doc.AB2I, "Aro interior 6005-2Z del hombro", "Aro endurecido")
    for i, (x,z) in enumerate(circulo(0,HOMBRO,RADIO_PISTA,range(0,360,45)),1):
        m.doc.getObject(f"AB2B{i:02d}").Shape = Part.makeSphere(RADIO_BOLA*.997,V(x,61,z))
    for i, y in enumerate((55.3,66.2),1):
        m.doc.getObject(f"AB2Z{i}").Shape = anillo(
            (0,y,HOMBRO),RADIO_PISTA+RADIO_BOLA-.08,RADIO_PISTA-RADIO_BOLA+.10,.5,Y)
    arbol = m.doc.AR07
    arbol.Shape = arbol.Shape.fuse([
        cilindro((0,-72,0),RADIO_EJE,149,Y),
        cilindro((0,53.5,0),15.,1.5,Y),
    ]).removeSplitter()
    servicio(arbol, "Eje de hombro Ø25 con brida de salida",
             "Tornear en 42CrMo4+QT, pilotar el rotor y mecanizar el asiento Ø25")
    cubo = m.doc.AR08
    cubo.Shape = cubo.Shape.cut(cilindro((0,-67,0),RADIO_EJE+.03,44,Y))
    ajustar_chaveta(m,"AB2K","Hombro",arbol,cubo,-63,36)
    m.doc.AB2R.Shape = anillo((0,67,0),16.0,RADIO_EJE+.05,1.2,Y)
    m.doc.AB2N.Shape = tuerca_ranurada(68.2,19.0,RADIO_EJE,7.0)
    servicio(m.doc.AB2N, "Tuerca ranurada de retención M25×1,5 del hombro",
             "Rosca nominal omitida en CAD, bloqueo mecánico con arandela")
    servicio(m.doc.AR031, "Placa motriz registrada del hombro con ocho asientos para M3",
             "Fresado y cajeado en corona Ø89 de acuerdo con el plano del AK80-64")


def montar_codo_r04(m, proveedor):
    cara = -35.75
    terminal = m.doc.AR11
    corona = anillo((L1,cara-8,0),50,40.15,8,Y)
    nervio = caja((L1-52,cara-8,-32),(15,9.75,64)).cut(
        cilindro((L1,cara-8,0),40.15,9.75,Y))
    ventana = cilindro((L1,cara-63,0),49.1,55,Y)
    pasante = cilindro((L1,cara-.01,0),18.25,9.5,Y)
    juego_eje = cilindro((L1,cara,0),RADIO_EJE+.20,14,Y)
    terminal.Shape = terminal.Shape.cut(ventana).fuse([corona,nervio]).cut(
        [pasante,juego_eje]).removeSplitter()
    lado_negativo = DireccionAxial(Y,-1)
    atornillado(m,"AB3F","Hombro",circulo(L1,0,44.5,range(0,360,45)),
                lado_negativo,terminal,None,-cara+3,11.2,2.8,5.4,2.9,nominal=3)
    servicio(terminal, "Puente del codo con corona registrada del AK80-64",
             "Fresado y centrado en corona Ø89; ocho asientos para tornillo M3")
    montante = caja((L1-52,-34,27),(10,11,30))
    travesano = caja((L1-52,-34,57),(13,105,9))
    poste = caja((L1-49,59,-25),(76,12,60)).fuse(
        caja((L1-49,59,35),(19,12,23))).cut(
        cilindro((L1,59,0),RADIO_RODAMIENTO,12,Y))
    asiento = anillo((L1,59,0),29.5,RADIO_RODAMIENTO,12,Y)
    horquilla = montante.fuse([travesano,poste,asiento]).removeSplitter()
    m.pieza("Hombro","AB3P","Horquilla reforzada y portarrodamientos del codo",
            horquilla,"Al 6061-T6","naranja",
            "Cartucho 6005-2Z Ø25 × Ø47 × 12 mm; puente de doble apoyo")
    cartucho(m,"AB3C","Hombro","Codo",(L1,59,0),Y,
             (RADIO_EJE,RADIO_RODAMIENTO,ANCHO_RODAMIENTO),8)
    m.doc.AB3CI.Shape = anillo((0,59,0),RADIO_PISTA-RADIO_BOLA,RADIO_EJE,12,Y)
    arbol = m.doc.AR13
    arbol.Shape = cilindro((0,cara,0),RADIO_EJE,116.75,Y).fuse([
        cilindro((0,cara,0),17.9,6,Y),
        cilindro((0,cara-4.3,0),10.45,4.3,Y),
        cilindro((0,58,0),15,1,Y),
    ]).removeSplitter()
    atornillado(m,"AB3U","Codo",circulo(0,0,14,range(30,360,60)),
                lado_negativo,arbol,None,-cara-2.7,9.9,2.92,6,3.25,nominal=4)
    servicio(arbol, "Eje de codo Ø25 con brida a piloto OEM",
             "Tornear en 42CrMo4+QT; seis tornillos M4 sobre círculo Ø28")
    servicio(m.doc.AR12,"Módulo planetario de codo AK80-64",
             "Accionamiento de catálogo de 48 N·m nominales")
    colocar_oem(m,proveedor/"ak80-64.step","AR12","Codo","AB3OEM",
                (L1,cara,0),(0,cara,0),17.62,8.45,.850)
    cubo = m.doc.AR14
    cubo.Shape = cubo.Shape.cut(cilindro((0,18,0),RADIO_EJE+.03,40,Y))
    ajustar_chaveta(m,"AB3K","Codo",arbol,cubo,22,32)
    m.pieza("Codo","AB3R","Arandela axial del codo",
            anillo((0,71,0),16,RADIO_EJE+.05,1.2,Y),"Acero","metal",
            "Arandela de bloqueo y regulación axial",retirable=True)
    m.pieza("Codo","AB3N","Tuerca ranurada de retención M25×1,5 del codo",
            tuerca_ranurada(72.2,19,RADIO_EJE,7),"Acero","acero",
            "Rosca nominal omitida en CAD; bloqueo con arandela",retirable=True)
    m.doc.AR27.Shape = caja((L1-9,cara-75.9,-7),(18,14,14))


def detallar_brazo_r04(m, proveedor):
    """Mantiene los seis marcos articulares con un codo y apoyos de mayor capacidad."""
    proveedor = Path(proveedor)
    reforzar_hombro(m, proveedor)
    montar_codo_r04(m, proveedor)
    montar_rollo(m)
    montar_inclinacion(m)
    montar_brida(m)
