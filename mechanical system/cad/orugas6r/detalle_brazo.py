"""Interfaces de montaje y transmisión directa de las articulaciones J2 a J6."""

from functools import lru_cache
from math import cos, radians, sin
from pathlib import Path

from cad.fase7.ensamblaje import Part, V, X, Y, app, anillo, caja, cilindro
from cad.orugas6r.geometria import G

L1 = G["largo_1"]
L2 = G["largo_2"]
D4 = G["eje4_a_eje5"]
D5 = G["eje5_a_eje6"]
HOMBRO = G["hombro_z"] - 334


def atornillado(modelo, codigo, grupo, centros, lado, soporte, alojamiento,
                cara, fondo, diametro, cabeza, altura, material="Acero", nominal=None):
    """Representa paso, cajeado de cabeza y cuerpo nominal de cada tornillo."""
    avellanados = []
    pasos = []
    asientos = []
    for indice, (u, v) in enumerate(centros, 1):
        punto = lado.punto(u, cara, v)
        cuerpo = cilindro(punto, diametro / 2, fondo, lado.eje)
        asiento = cilindro(lado.punto(u, cara - altura, v), cabeza / 2, altura, lado.eje)
        radios_hex = circulo(u, v, cabeza * 0.27, range(0,360,60))
        perfil = [V(*lado.punto(a,cara-altura,b)) for a,b in radios_hex]
        hexagono = Part.Face(Part.makePolygon([*perfil,perfil[0]]))
        tornillo = cuerpo.fuse(asiento).cut(hexagono.extrude(lado.eje*(altura*.60)))
        modelo.pieza(grupo, f"{codigo}{indice:02d}", f"Tornillo de unión M{nominal or diametro:g}",
                     tornillo, material, "metal",
                     "Cabeza cilíndrica, rosca nominal y caras de asiento",
                     familia=f"{codigo}_TORN", retirable=True)
        pasos.append(cilindro(punto, diametro / 2 + 0.12, fondo, lado.eje))
        avellanados.append(cilindro(lado.punto(u, cara - altura, v), cabeza / 2 + 0.18,
                                     altura, lado.eje))
        asientos.append(cilindro(punto, diametro / 2, fondo, lado.eje))
    soporte.Shape = soporte.Shape.cut(pasos + avellanados)
    if alojamiento is not None:
        alojamiento.Shape = alojamiento.Shape.cut(asientos)


class DireccionAxial:
    """Convierte coordenadas (transversal, axial, altura) a la pieza real."""

    def __init__(self, eje, signo=1):
        self.eje = eje * signo
        self.axial_x = eje == X
        self.signo = signo

    def punto(self, u, axial, v):
        coordenada_axial = axial * self.signo
        return (coordenada_axial, u, v) if self.axial_x else (u, coordenada_axial, v)


def circulo(centro_u, centro_v, radio, angulos):
    return [(centro_u + radio * cos(radians(a)), centro_v + radio * sin(radians(a)))
            for a in angulos]


def cartucho(modelo, codigo, fijo, movil, punto, eje, dimensiones, cantidad, escudo=True):
    """Rodamiento compuesto por discos, cuerpos rodantes y escudos nominales."""
    radio_eje, radio_ext, ancho = dimensiones
    radio_pista = (radio_eje + radio_ext) / 2
    radio_bola = min(ancho * 0.21, (radio_ext - radio_eje) * 0.26)
    radio_int = radio_pista - radio_bola
    radio_aro = radio_pista + radio_bola
    aros = [
        ("E", fijo, "Aro exterior del rodamiento", radio_ext, radio_aro),
        ("I", movil, "Aro interior del rodamiento", radio_int, radio_eje),
    ]
    for id_aro, grupo, nombre, exterior, interior in aros:
        modelo.pieza(grupo, codigo + id_aro, nombre,
                     anillo(punto, exterior, interior, ancho, eje),
                     "Acero", "acero", "Aro endurecido con dimensiones nominales de alojamiento")
    for i, (u, v) in enumerate(circulo(0, 0, radio_pista, range(0, 360, 360 // cantidad)), 1):
        x, y, z = punto
        centro = (x + ancho / 2, y + u, z + v) if eje == X else (x + u, y + ancho / 2, z + v)
        esfera = Part.makeSphere(radio_bola * 0.997, V(*centro))
        modelo.pieza(fijo, f"{codigo}B{i:02d}", "Elemento rodante del cartucho",
                     esfera, "Acero", "metal", "Bola endurecida, geometría representativa",
                     familia=codigo + "_BOLAS")
    if escudo:
        for i, distancia in enumerate((0.2, ancho - 0.6), 1):
            centro = tuple(base + distancia * d for base, d in zip(punto, (eje.x, eje.y, eje.z)))
            modelo.pieza(fijo, f"{codigo}Z{i}", "Blindaje metálico del rodamiento",
                         anillo(centro, radio_aro - 0.08, radio_int + 0.10, 0.4, eje),
                         "Acero", "metal", "Escudo metálico con holgura frente al aro móvil")


def tuerca_ranurada(y, exterior, interior, ancho):
    base = anillo((0,y,0),exterior,interior,ancho,Y)
    ranuras = [cilindro((u,y,v),1.4,ancho,Y)
               for u,v in circulo(0,0,exterior,range(0,360,90))]
    return base.cut(ranuras)


def servicio(objeto, titulo, proceso):
    objeto.Label = f"{objeto.Name} · {titulo}"
    objeto.Proceso = proceso


def acople_chavetado(modelo, codigo, grupo, eje, cubo, y, longitud, radio):
    """Chaveta ajustada al eje y alojada en el chavetero del cubo."""
    perfil = caja((radio - 1.6, y, -2.5), (3.6, longitud, 5.0))
    alojamiento = caja((radio - 1.65, y - 0.15, -2.55), (3.80, longitud + 0.30, 5.10))
    eje.Shape = eje.Shape.cut(perfil)
    cubo.Shape = cubo.Shape.cut(alojamiento)
    modelo.pieza(grupo, codigo, "Chaveta paralela de transmisión",
                 perfil, "Acero", "metal", "Chaveta longitudinal con testigos de fin de asiento",
                 retirable=True)


def montar_hombro(m, proveedor):
    lado = DireccionAxial(Y, -1)
    # El patrón corresponde al adaptador de integración. El cuerpo de R02 es una envolvente.
    if proveedor is None:
        atornillado(m, "AB2F", "Giro", circulo(0, HOMBRO, 30, (45, 135, 225, 315)),
                    lado, m.doc.AR031, m.doc.AR05, 73, 10, 4, 7, 4)
    else:
        corona = anillo((0, -86, HOMBRO), 50, 40.15, 8, Y)
        placa = m.doc.AR031
        placa.Shape = placa.Shape.cut(cilindro((0, -78, HOMBRO), 18.25, 9, Y)).fuse(corona)
        atornillado(m, "AB2F", "Giro", circulo(0, HOMBRO, 44.5, range(0, 360, 45)),
                    lado, placa, None, 81, 11.2, 2.8, 5.4, 2.9, nominal=3)
    servicio(m.doc.AR031, "Placa motriz del hombro con cuatro asientos para M4",
             "Fresado, mandrinado y cajeado de cabeza; patrón de integración")
    # En el lateral libre, el tubo Ø20 atraviesa un 6904 y queda retenido fuera de placa.
    otro_lado = m.doc.AR032
    otro_lado.Shape = otro_lado.Shape.cut(cilindro((0, 55, HOMBRO), 18.5, 9, Y))
    aro = m.doc.AR06
    # El componente del modelo inicial pasa a representar el portaescudo exterior.
    aro.Shape = anillo((0, 55, HOMBRO), 18.5, 15.8, 9, Y)
    servicio(aro, "Aro exterior 6904 del apoyo libre J2",
             "Rodamiento de envolvente Ø20 × Ø37 × 9 mm")
    m.pieza("Hombro", "AB2I", "Aro interior 6904 del hombro",
            anillo((0, 55, 0), 12.7, 10, 9, Y), "Acero", "metal", "Aro endurecido")
    for i, (u, v) in enumerate(circulo(0, HOMBRO, 14.25, (0,45,90,135,180,225,270,315)), 1):
        m.pieza("Giro", f"AB2B{i:02d}", "Bola del rodamiento J2",
                 Part.makeSphere(1.52, V(u, 59.5, v)), "Acero", "metal",
                 "Disposición interna representativa", familia="AB2_BOLAS")
    for i, y in enumerate((55.3, 63.2), 1):
        m.pieza("Giro", f"AB2Z{i}", "Escudo metálico del apoyo libre J2",
                 anillo((0, y, HOMBRO), 15.7, 12.8, 0.5, Y), "Acero", "metal",
                 "Protector sin contacto con el aro móvil")
    arbol = m.doc.AR07
    arbol.Shape = cilindro((0, -78, 0), 10, 149, Y)
    if proveedor is None:
        arbol.Shape = arbol.Shape.fuse(cilindro((0, -82, 0), 14.8, 4, Y))
    else:
        arbol.Shape = arbol.Shape.fuse([cilindro((0,-78,0),17.9,6,Y),
                                       cilindro((0,-82.3,0),10.45,4.3,Y)])
        atornillado(m, "AB2U", "Hombro", circulo(0, 0, 14, range(30, 360, 60)),
                    lado, arbol, None, 75.3, 9.9, 2.92, 6, 3.25, nominal=4)
        colocar_oem(m, proveedor/"ak80-64.step", "AR05", "Hombro", "AB2OEM",
                    (0,-78,HOMBRO), (0,-78,0), 17.62, 8.45, .850)
    m.pieza("Hombro", "AB2R", "Arandela axial de apoyo J2",
            anillo((0, 64, 0), 14.5, 10.05, 1.2, Y), "Acero", "metal",
            "Arandela de bloqueo y regulación axial", retirable=True)
    m.pieza("Hombro", "AB2N", "Tuerca ranurada de retención del hombro",
            tuerca_ranurada(65.2,14.6,10.0,5.0), "Acero", "acero",
            "Retención axial nominal M20×1; rosca omitida en CAD", retirable=True)
    acople_chavetado(m, "AB2K", "Hombro", arbol, m.doc.AR08, -63, 36, 10)


def montar_codo(m, proveedor):
    # Soporte atornillado con cara registrada, pestaña exterior y dos ramas unidas.
    terminal = m.doc.AR11
    if proveedor is None:
        registro = anillo((L1, -35.75, 0), 34, 15.1, 6.5, Y)
        terminal.Shape = terminal.Shape.fuse(registro).cut(cilindro((L1,-35.75,0),14.9,6.6,Y))
        atornillado(m, "AB3F", "Hombro", circulo(L1, 0, 25, (45,135,225,315)),
                    DireccionAxial(Y,-1), terminal, m.doc.AR12, 33, 8, 4, 7, 3.75)
    else:
        ventana = cilindro((L1,-98,0),49.08,52.05,Y)
        cuello = cilindro((L1,-45.95,0),41.17,10.2,Y)
        registro = anillo((L1,-45.95,0),49.65,41.17,7.0,Y)
        eje_libre = cilindro((L1,-36,0),16.5,6.5,Y)
        terminal.Shape = terminal.Shape.cut([ventana,cuello,eje_libre]).fuse(registro)
        atornillado(m, "AB3F", "Hombro", circulo(L1, 0, 45, range(30, 360, 60)),
                    DireccionAxial(Y,-1), terminal, None, 42.4, 10.3, 3.7, 6.6, 3.4, nominal=4)
    servicio(terminal, "Puente y asiento registrado de montaje del codo",
             "Fresado, centrado y alojamiento de cabezas en corona")
    montante = caja((L1 - 52, -34, 27), (10, 11, 30))
    travesaño = caja((L1 - 52, -34, 57), (13, 102, 9))
    poste = caja((L1 - 49, 59, -22), (72, 9, 57)).fuse(
             caja((L1 - 49, 59, 35), (19, 9, 23)))
    poste = poste.cut(cilindro((L1, 59, 0), 18.5, 9, Y))
    marco = montante.fuse([travesaño, poste]).removeSplitter()
    m.pieza("Hombro", "AB3P", "Horquilla externa de apoyo del codo",
            marco, "Al 6061-T6", "naranja", "Cartucho de Ø37, puente y placa solidaria de apoyo")
    cartucho(m, "AB3C", "Hombro", "Codo", (L1,59,0), Y, (10,18.5,9), 8)
    # Las piezas del aro interior se describen en el marco del codo, donde x=0.
    m.doc.AB3CI.Shape = anillo((0, 59, 0), 12.36, 10, 9, Y)
    arbol = m.doc.AR13
    arbol.Shape = cilindro((0,-35.75,0),11,94.75,Y).fuse(cilindro((0,59,0),10,16,Y))
    if proveedor is None:
        arbol.Shape = arbol.Shape.fuse(cilindro((0,-39.25,0),10.8,3.5,Y))
    else:
        arbol.Shape = arbol.Shape.fuse([cilindro((0,-35.75,0),16,6,Y),
                                       cilindro((0,-40.55,0),8.95,4.8,Y)])
        atornillado(m, "AB3U", "Codo", circulo(0, 0, 12, range(0, 360, 60)),
                    DireccionAxial(Y,-1), arbol, None, 32.95, 8.5, 3.7, 6.0, 3.15, nominal=4)
        colocar_oem(m, proveedor/"ak10-9-v2.step", "AR12", "Codo", "AB3OEM",
                    (L1,-35.75,0), (0,-35.75,0), 27.30, 7.03, .960)
    m.pieza("Codo", "AB3R", "Arandela y cara de retención del codo",
            anillo((0,68,0),14.5,10.05,1.2,Y), "Acero","metal",
            "Arandela de regulación axial",retirable=True)
    m.pieza("Codo", "AB3N", "Tuerca de retención del codo",
            tuerca_ranurada(69.2,14.5,10,5.0), "Acero","acero",
            "Unión M20×1 nominal; rosca omitida en CAD",retirable=True)
    acople_chavetado(m,"AB3K","Codo",arbol,m.doc.AR14,22,34,11)


def montar_rollo(m):
    lado = DireccionAxial(X, 1)
    # Soporte de estator con entradas accesibles desde el antebrazo.
    atornillado(m, "AB4F", "Codo", circulo(0, 0, 16, (45,135,225,315)),
                lado, m.doc.AR17, m.doc.AR18, L2-51, 13, 2.5, 4.5, 2.0)
    # La envolvente comercial concede un registro de salida independiente.
    m.doc.AR18.Shape = m.doc.AR18.Shape.cut(cilindro((L2 - 5.0,0,0), 21.5, 5, X))
    salida = m.pieza("Rollo", "AB4R", "Disco de salida registrado J4",
                     anillo((-5.0,0,0),21.35,8.2,5.0,X), "Acero","metal",
                     "Piloto ajustado con paso para el conector y roscas M3")
    servicio(m.doc.AR19, "Adaptador de giro J4 con alojamiento de fijaciones y paso eléctrico",
             "Torneado y cajeado desde la cara de horquilla")
    atornillado(m, "AB4U", "Rollo", circulo(0,0,16,(0,90,180,270)),
                DireccionAxial(X,-1), m.doc.AR19, salida, -8.5, 12, 3, 5.5, 3)


def montar_inclinacion(m):
    # Dos tornillos del soporte motriz fijan su estator a la cara de horquilla.
    atornillado(m, "AB5F", "Rollo", [(D4-13, -10), (D4-13, 10)],
                DireccionAxial(Y,-1), m.doc.AR20, m.doc.AR21, 30.0, 7, 2.5, 4.5, 2)
    # La rama opuesta lleva un rodamiento delgado. La horquilla termina en y=33.
    apoyo = m.doc.AR20
    apoyo.Shape = apoyo.Shape.cut(cilindro((D4,28,0),10.5,5,Y))
    cartucho(m, "AB5C", "Rollo", "Inclinacion", (D4,28.5,0),Y,(7.5,10.5,4),8)
    r_pista = 9.0
    r_bola = 0.78
    m.doc.AB5CI.Shape = anillo((0,28.5,0),r_pista-r_bola,7.5,4,Y)
    arbol = m.doc.AR22
    arbol.Shape = cilindro((0,-33,0),9,61,Y).fuse(
        [cilindro((0,28,0),7.5,10,Y), cilindro((0,-36,0),8.8,3,Y)])
    m.pieza("Inclinacion", "AB5R", "Arandela exterior de la muñeca",
            anillo((0,32.5,0),9.6,7.53,1,Y), "Acero","metal",
            "Regulación axial nominal",retirable=True)
    m.pieza("Inclinacion", "AB5N", "Tuerca del eje transversal de muñeca",
            tuerca_ranurada(33.5,9.4,7.5,4), "Acero","acero",
            "Retención con rosca nominal M15×1 omitida en CAD",retirable=True)


def montar_brida(m):
    m.doc.AR25.Shape = m.doc.AR25.Shape.cut(cilindro((D5-4.0,0,0),21.5,4,X))
    m.pieza("Brida", "AB6R", "Salida registrada del motor de brida",
            anillo((-4.0,0,0),21.35,8.05,4,X), "Acero","metal",
            "Acoplamiento de giro directo; piloto de la brida de herramienta")


def colocar_oem(m, archivo, codigo_fijo, grupo_movil, codigo_movil, fijo, movil,
                radio, profundidad, masa):
    """Divide el STEP OEM en carcasa y cara móvil alrededor de su costura."""
    original = Part.read(str(archivo))
    recorte = cilindro((-profundidad,0,0),radio,profundidad+.01,X)
    rotor = original.common(recorte)
    estator = original.cut(recorte)
    assert rotor.Solids and estator.Solids
    assert abs(rotor.Volume + estator.Volume - original.Volume) < .05
    rotacion = app.Rotation(X,Y)
    rotor.Placement = app.Placement(V(*movil),rotacion)*rotor.Placement
    estator.Placement = app.Placement(V(*fijo),rotacion)*estator.Placement
    elemento = m.doc.getObject(codigo_fijo)
    elemento.Shape = estator
    servicio(elemento, elemento.Label.split(" · ")[1],
             "STEP del proveedor, carcasa y rotor separados mediante corte de integración")
    fila = next(f for f in m.items if f.objeto.Name == codigo_fijo)
    masa_rotor = masa * rotor.Volume / original.Volume
    fila.masa_nominal = masa - masa_rotor
    elemento.MasaNominalKg = fila.masa_nominal
    m.pieza(grupo_movil,codigo_movil,"Cara giratoria y piloto del accionamiento de catálogo",
            rotor,"Conjunto","metal","STEP de fabricante; porción frontal separada para movimiento",
            masa=masa_rotor)


def detallar_brazo(modelo, proveedor=None):
    """Añade los mecanismos de apoyo, fijación y transmisión de J2 a J6 a AETHER."""
    carpeta = Path(proveedor) if proveedor is not None else None
    montar_hombro(modelo, carpeta)
    montar_codo(modelo, carpeta)
    montar_rollo(modelo)
    montar_inclinacion(modelo)
    montar_brida(modelo)
