"""Transmisión, apoyos, guías y fijaciones de la pinza R03 en el marco de Brida."""

from math import asin, cos, pi, sin, sqrt
from pathlib import Path

from cad.fase7.ensamblaje import app, Part, V, X, Y, Z, caja, cilindro, anillo
from cad.orugas6r.geometria import PINZA_R03

PASO_CORREA = PINZA_R03["paso_correa_mm"]
ANCHO_CORREA = PINZA_R03["ancho_correa_mm"]
DIENTES_MOTOR = PINZA_R03["dientes_motor"]
DIENTES_HUSILLO = PINZA_R03["dientes_husillo"]
LONGITUD_CORREA = PINZA_R03["longitud_correa_mm"]
PASO_HUSILLO = PINZA_R03["paso_husillo_mm"]
X_HUSILLO = 48.0
Y_CORREA = -4.0
Z_GUIAS = (-13.5, 13.5)


def longitud_correa(distancia, menor, mayor):
    diferencia = mayor - menor
    return (2*sqrt(distancia**2-diferencia**2) + pi*(menor+mayor)
            + 2*diferencia*asin(diferencia/distancia))


def distancia_entre_ejes(longitud, menor, mayor):
    inferior, superior = mayor-menor+1e-6, longitud/2
    for _ in range(48):
        medio = (inferior+superior)/2
        if longitud_correa(medio, menor, mayor) < longitud:
            inferior = medio
        else:
            superior = medio
    return (inferior+superior)/2


R_MOTOR = DIENTES_MOTOR*PASO_CORREA/(2*pi)
R_HUSILLO = DIENTES_HUSILLO*PASO_CORREA/(2*pi)
CENTROS = distancia_entre_ejes(LONGITUD_CORREA, R_MOTOR, R_HUSILLO)
X_MOTOR = X_HUSILLO-CENTROS


def perfil_xz(puntos, y, ancho):
    perfil = [V(x, y, z) for x,z in puntos]
    return Part.Face(Part.makePolygon([*perfil,perfil[0]])).extrude(Y*ancho)


def polea(x, radio, dientes, diametro):
    puntos = [(x+r*cos(a),r*sin(a))
              for indice in range(dientes)
              for delta,r in [(-.50,radio-.95),(-.26,radio-.25),(.26,radio-.25),(.50,radio-.95)]
              for a in [(indice+delta)*2*pi/dientes]]
    # Cada valle se comparte entre dos dientes contiguos.
    puntos = [p for i,p in enumerate(puntos) if i % 4 != 3]
    cuerpo = perfil_xz(puntos,Y_CORREA,ANCHO_CORREA)
    for y in (Y_CORREA-.8,Y_CORREA+ANCHO_CORREA):
        cuerpo = cuerpo.fuse(cilindro((x,y,0),radio+1.15,.8,Y))
    return cuerpo.cut(cilindro((x,Y_CORREA-.9,0),diametro/2,ANCHO_CORREA+1.8,Y)).removeSplitter()


def correa(poleas):
    """Representa recorrido, ancho y dientes a paso nominal en posición indexada."""
    beta = asin((R_HUSILLO-R_MOTOR)/CENTROS)
    superior, inferior = pi/2+beta, 3*pi/2-beta
    recta = sqrt(CENTROS**2-(R_HUSILLO-R_MOTOR)**2)
    arco_mayor = R_HUSILLO*(pi+2*beta)
    arco_menor = R_MOTOR*(pi-2*beta)

    def punto(longitud):
        if longitud < recta:
            u=longitud/recta
            x=X_MOTOR+CENTROS*u
            r=R_MOTOR+(R_HUSILLO-R_MOTOR)*u
            a=superior
        elif longitud < recta+arco_mayor:
            x,r=X_HUSILLO,R_HUSILLO
            a=superior-(longitud-recta)/r
        elif longitud < 2*recta+arco_mayor:
            u=(longitud-recta-arco_mayor)/recta
            x=X_HUSILLO-CENTROS*u
            r=R_HUSILLO-(R_HUSILLO-R_MOTOR)*u
            a=inferior
        else:
            x,r=X_MOTOR,R_MOTOR
            a=inferior-(longitud-2*recta-arco_mayor)/r
        return (x,r,a)

    assert abs(2*recta+arco_mayor+arco_menor-LONGITUD_CORREA)<1e-8
    def contorno(exterior):
        coords=[]
        muestras=6*round(LONGITUD_CORREA/PASO_CORREA)
        for i in range(muestras):
            x,r,a=punto(i*LONGITUD_CORREA/muestras)
            offset=.77 if exterior else -(.68 if i % 6 in (2,3) else .28)
            coords.append((x+(r+offset)*cos(a),(r+offset)*sin(a)))
        return coords

    exterior=perfil_xz(contorno(True),Y_CORREA,ANCHO_CORREA)
    hueco=perfil_xz(contorno(False),Y_CORREA-.05,ANCHO_CORREA+.1)
    # Se recorta el contacto indexado con perfiles simplificados en vez de sumar ambos volúmenes.
    return exterior.cut(hueco).cut(poleas).removeSplitter()


def taladros(forma, centros, radio, largo, eje):
    return forma.cut([cilindro(centro,radio,largo,eje) for centro in centros])


def tornillo(entrada, eje, radio, largo, radio_cabeza, largo_cabeza):
    centro=V(*entrada)
    cabeza=centro+eje*largo
    return cilindro(entrada,radio,largo,eje).fuse(
        cilindro((cabeza.x,cabeza.y,cabeza.z),radio_cabeza,largo_cabeza,eje)).removeSplitter()


def construir_pinza_detallada(m, tcp, proveedor=None):
    def fijo(codigo,titulo,forma,material="Al 6061-T6",color="acero",proceso="Mecanizado",
             masa=None,familia=None,retirable=False):
        return m.pieza("Brida",codigo,titulo,forma,material,color,proceso,masa,familia,retirable)

    # Interfaz medida en el STEP oficial AK40-10. Faro de salida en x=0.
    fijaciones_brida=[(0,y,z) for y,z in ((13.480,-.744),(-6.096,12.045),(-7.384,-11.302))]
    brida=anillo((0,0,0),25,6,8,X).cut(cilindro((0,0,0),7.55,1.8,X))
    brida=taladros(brida,fijaciones_brida,1.4,8,X)
    brida=taladros(brida,[(4.75,y,z) for _,y,z in fijaciones_brida],2.36,3.25,X)
    # Lengüeta integral de la brida; el travesaño y la placa motriz se desmontan.
    soporte=caja((8,-15,18),(32,30,4))
    cruces=[(38,y,17.9) for y in (-11,11)]
    placa_pts=[(x,-6.5,17.9) for x in (13,33)]
    soporte=taladros(soporte,cruces,1.65,4.2,Z)
    soporte=taladros(soporte,placa_pts,1.15,4.2,Z)
    fijo("PI01","Brida integral Ø50 con registro Ø15,1 para AK40-10",
         brida.fuse(soporte).removeSplitter(),
         "Al 6061-T6","acero","Fresado de bloque y anodizado; pasante Ø12 y orificios con cajeados")
    for i,(_,y,z) in enumerate(fijaciones_brida,1):
        fijo(f"PI01T{i}","Fijación axial M2,5 de la brida",
             tornillo((-3,y,z),X,.975,7.75,2.27,2.45),"Acero","metal",
             "ISO 4762, rosca representada por diámetro menor",familia="AC-PIN-M25")

    ubicaciones_tapas=[(x,y,17.9) for x in (42,55) for y in (-82.5,82.5)]
    cubierta=caja((36,-86,18),(23.5,172,4))
    asiento=caja((35.99,-15.05,17.95),(4.06,30.1,4.1))
    # Talón inferior integrado para llevar la carga del travesaño a la lengüeta.
    solapa=caja((34,-14.95,15.2),(12,29.9,2.8))
    solapa=solapa.cut(caja((33.9,-8.01,15.19),(12.2,3.04,2.82)))
    solapa=solapa.cut(cilindro((X_HUSILLO,-86.1,Z_GUIAS[1]),3.12,172.2,Y))
    cubierta=cubierta.cut(asiento).fuse(solapa).removeSplitter()
    cubierta=taladros(cubierta,ubicaciones_tapas,1.65,4.2,Z)
    cubierta=taladros(cubierta,[(x,y,15.4) for x,y,_ in cruces],1.24,2.65,Z)
    for i,(x,y,_) in enumerate(cruces,1):
        fijo(f"PI09T{i}","Tornillo M3 de travesaño a lengüeta de brida",
             tornillo((x,y,15.45),Z,1.20,6.6,2.65,2.3),"Acero","metal",
             "Rosca por diámetro menor y apriete desde +Z",familia="AC-PIN-M3")
    puntos_guarda=[(57.3,y,17.9) for y in (4.35,9.35)]
    cubierta=taladros(cubierta,puntos_guarda,1.2,4.2,Z)
    fijo("PI09","Travesaño rigidizador y placa de soportes",cubierta,
         proceso="Corte y fresado de superficies de asiento")

    # Motor de catálogo cuyo eje D se verifica con alojamiento y tornillos en la placa tensora.
    fuente=(proveedor or Path(__file__).with_name("proveedores"))/"pololu-5703.step"
    compra=Part.read(str(fuente))
    if len(compra.Solids)!=1 or not compra.isValid():
        raise ValueError("El STEP oficial Pololu 5703 no contiene el cuerpo esperado")
    motor=compra.Solids[0].copy()
    motor.Placement=app.Placement(V(X_MOTOR-30.875,-26.375,0),app.Rotation(X,-90))*motor.Placement
    fijo("PI03","Motorreductor Pololu 5703 · STEP original con eje D",
         motor,"Conjunto","azul","20,4:1, 24 V. Archivo oficial, reorientado sin modificar su geometría",.084,
         retirable=True)
    m.reserva("17","Motor, eje D y terminales de la pinza",
              (X_MOTOR-13.3,-74,-13.3),(26.6,79,26.6),
              "Retirar guarda, polea y tornillos M3; extraer hacia −Y","PI03","Brida")

    placa=caja((X_MOTOR-14,-8,-13),(X_HUSILLO-X_MOTOR+25.5,3,31))
    resalte=cilindro((X_MOTOR,-8.05,0),3.7,3.1,Y)
    cavidades=[cilindro((X_MOTOR+d,-8.05,z),1.7,3.1,Y) for z in (-8.5,8.5) for d in (-1.25,1.25)]
    ranuras=[caja((X_MOTOR-1.25,-8.05,z-1.7),(2.5,3.1,3.4)) for z in (-8.5,8.5)]
    vias=[cilindro((X_HUSILLO,-8.05,z),r,3.1,Y)
          for z,r in ((0,4.2),(Z_GUIAS[0],3.2),(Z_GUIAS[1],3.2))]
    placa=placa.cut([resalte,*cavidades,*ranuras,*vias])
    # El paso del eje D acompaña el ajuste longitudinal del motor.
    placa=placa.cut(caja((X_MOTOR-1.25,-8.05,-3.7),(2.5,3.1,7.4)).fuse(
        cilindro((X_MOTOR-1.25,-8.05,0),3.7,3.1,Y)).fuse(
        cilindro((X_MOTOR+1.25,-8.05,0),3.7,3.1,Y)))
    cajeados=[cilindro((X_MOTOR+d,-6.7,z),2.72,1.75,Y) for z in (-8.5,8.5) for d in (-1.25,1.25)]
    ranuras_cabeza=[caja((X_MOTOR-1.25,-6.7,z-2.72),(2.5,1.75,5.44)) for z in (-8.5,8.5)]
    placa=placa.cut([*cajeados,*ranuras_cabeza])
    placa=taladros(placa,[(x,y,14.8) for x,y,_ in placa_pts],.86,3.25,Z)
    for i,(x,y,_) in enumerate(placa_pts,1):
        fijo(f"PI02T{i}","Tornillo M2 de placa tensora a brida",
             tornillo((x,y,14.85),Z,.82,7.19,1.92,1.6),"Acero","metal",
             "Rosca ciega en la placa, acceso desde +Z",familia="AC-PIN-M2")
    fijo("PI12","Soporte tensor · correderas del motor ±1,25 mm",placa,
         proceso="Ranurar tornillos M3 y eje para puesta en tensión")
    for i,z in enumerate((-8.5,8.5),1):
        fijo(f"PI12T{i}","Tornillo M3 × 7 de ajuste del motor",
             tornillo((X_MOTOR,-11.9,z),Y,1.22,5.25,2.63,1.6),
             "Acero","metal","Cabeza baja alojada en ranura. Rosca por diámetro menor en CAD",familia="AC-PIN-M3")

    motriz=polea(X_MOTOR,R_MOTOR,DIENTES_MOTOR,4.12)
    conducida=polea(X_HUSILLO,R_HUSILLO,DIENTES_HUSILLO,8.14)
    # Retención por prisioneros radiales de cabeza enrasada. En la motriz presiona
    # la cara plana del eje; en la conducida presiona un plano fresado central.
    contornos_poleas=[motriz.copy(),conducida.copy()]
    for x,z_plano,rp,forma,codigo in [
            (X_MOTOR,-1.5,R_MOTOR,motriz,"PI13P"),
            (X_HUSILLO,3.5,R_HUSILLO,conducida,"PI14P")]:
        eje=Z if z_plano>0 else -Z
        largo=rp-.98-abs(z_plano)
        canal=cilindro((x,-1,z_plano),1.07,largo+.07,eje)
        if codigo=="PI13P":
            motriz=forma.cut(canal)
        else:
            conducida=forma.cut(canal)
        fijo(codigo,"Prisionero radial M2 en plano de eje",
             cilindro((x,-1,z_plano),.98,largo,eje),"Acero","metal",
             "Prisionero enrasado, accesible tras liberar la correa",familia="AC-PIN-PRIS-M2")

    correa_texto=f"{PASO_CORREA:g} mm de paso y ancho útil {ANCHO_CORREA:g} mm"
    fijo("PI13",f"Polea motriz de {DIENTES_MOTOR} dientes",motriz,
         proceso=f"{correa_texto}, agujero Ø4,12")
    fijo("PI14",f"Polea de husillo de {DIENTES_HUSILLO} dientes",conducida,
         proceso=f"{correa_texto}, agujero Ø8,14")
    fijo("PI15",f"Correa síncrona cerrada de {LONGITUD_CORREA/PASO_CORREA:.0f} dientes",
         correa(contornos_poleas),"Poliuretano","grafito",
         f"{correa_texto}, longitud primitiva {LONGITUD_CORREA:g} mm")

    for i,z in enumerate(Z_GUIAS,1):
        guia=cilindro((X_HUSILLO,-86,z),3,172,Y)
        for j,sentido in enumerate((-1,1),1):
            guia=guia.cut(cilindro((X_HUSILLO,83*sentido,z),1.2,3,Y*sentido))
            fijo(f"PI24{i}{j}","Retén axial roscado de guía",
                 tornillo((X_HUSILLO,83.1*sentido,z),Y*sentido,1.15,2.95,3.6,1.55),
                 "Acero","metal","Tapón y tope metálico desmontable",familia="AC-PIN-RETEN")
        fijo(f"PI05{i}","Guía rectificada Ø6 × 172",
             guia,"Acero","metal","Acero rectificado; taladros axiales para topes",familia="GUIA-PIN-6")
    husillo=cilindro((X_HUSILLO,-88,0),4,176,Y)
    husillo=husillo.cut(caja((X_HUSILLO-4.2,-4.8,3.5),(8.4,7.6,1)))
    husillo=husillo.fuse(cilindro((X_HUSILLO,-80,0),5,1,Y)).removeSplitter()
    paso_texto=f"{PASO_HUSILLO:g}".replace(".",",")
    fijo("PI053",f"Husillo TR8×{paso_texto} bilateral · mano derecha e izquierda",
         husillo,"Acero","metal",
         "Tornear dos roscas opuestas, plano de polea y tope axial. Roscas por diámetro mayor")
    for i,(lado,y) in enumerate((("fijo",-86),("flotante",79)),1):
        soporte=caja((37,y,-18),(23,7,36))
        soporte=taladros(soporte,[(X_HUSILLO,y,z) for z in Z_GUIAS],3.05,7,Y)
        soporte=soporte.cut(cilindro((X_HUSILLO,y,0),8.05,7,Y))
        if i==1:
            hombro=anillo((X_HUSILLO,y,0),8.08,6.25,1,Y)
            soporte=soporte.fuse(hombro).removeSplitter()
        y_tornillo=y+3.5
        soporte=taladros(soporte,[(x,y_tornillo,8) for x in (42,55)],1.5,10,Z)
        fijo(f"PI04{i}",f"Cartucho {lado} del husillo y asiento de guías",soporte,
             proceso="Escariar guías Ø6 y cajera de rodamiento Ø16")
        interior=y+1 if i==1 else y
        fijo(f"PI16{i}",f"Rodamiento 688-2Z Ø8/16 × 5, lado {lado}",
             anillo((X_HUSILLO,interior,0),8,4,5,Y),"Acero","metal",
             "Lado fijo con retención axial; lado flotante con recorrido de dilatación",
             familia="ROD-PIN-688")
        if i==1:
            fijo("PI17","Anillo de retención axial del extremo fijo",
                 anillo((X_HUSILLO,-87,0),6.05,4,2,Y),"Acero","metal",
                 "Collar de eje contra aro interior del rodamiento fijo")
            fijo("PI17A","Anillo de retención del aro exterior fijo",
                 anillo((X_HUSILLO,-80,0),8.0,6.2,1,Y),"Acero","metal",
                 "Circlip en ranura, junto al hombro del alojamiento fijo")
        for j,x in enumerate((42,55),1):
            fijo(f"PI18{i}{j}","Tornillo M3 de cartucho a travesaño",
                 tornillo((x,y_tornillo,13.5),Z,1.45,8.55,2.65,2.3),
                 "Acero","metal","Montaje desde +Z con herramienta hexagonal",familia="AC-PIN-M3")

    # Guarda abierta hacia −Y. Se puede sacar hacia +Y después de quitar sus dos tornillos.
    carcasa=caja((X_MOTOR-8,-4.8,-10.35),(X_HUSILLO-X_MOTOR+17.5,9.6,20.7))
    carcasa=carcasa.cut(caja((X_MOTOR-6.7,-4.85,-9.3),(X_HUSILLO-X_MOTOR+15.5,8.5,18.6)))
    carcasa=carcasa.cut(cilindro((X_MOTOR,3.60,0),2.3,1.25,Y)).cut(
         cilindro((X_HUSILLO,3.60,0),4.3,1.25,Y))
    soporte_tapa=caja((55,3.9,9.6),(4.5,7.1,8.4))
    carcasa=carcasa.fuse(soporte_tapa).removeSplitter()
    carcasa=taladros(carcasa,[(57.3,y,15) for y in (4.35,9.35)],1.0,3,Z)
    fijo("PI19","Guarda de las poleas y de la correa",carcasa,
         "Al 6061-T6","grafito","Tapa desmontable hacia +Y retirando sus dos tornillos",
         retirable=True)
    for j,y in enumerate((4.35,9.35),1):
        fijo(f"PI19T{j}","Tornillo M2 de guarda a travesaño",
             tornillo((57.3,y,15.25),Z,.95,6.8,1.9,1.6),"Acero","metal",
             "Retirable desde +Z",familia="AC-PIN-M2")

    for i,s in enumerate((-1,1),1):
        nombre=f"Dedo{i}"
        m.grupo(nombre,f"Mordaza {i} · corredera y tuerca de {'mano derecha' if s>0 else 'mano izquierda'}","Brida")
        m.grupos[nombre].setExpression("Placement.Base.y",f"{s} * Parametros.LuzPinza / 2")
        carro=caja((42,-8,-18),(15,16,36))
        carro=carro.cut(caja((42.25,-8.1,-6),(11.5,16.2,12)))
        carro=taladros(carro,[(X_HUSILLO,-8,z) for z in Z_GUIAS],4.17,16,Y)
        y_base=8 if s>0 else -12
        y_placa=3 if s>0 else -10
        pie=caja((52.3,y_base,-9),(8.7,4,18))
        dedo=pie.fuse(caja((60,y_placa,-9),(tcp+23-60,7,18))).removeSplitter()
        perforaciones=[(55,-12.1,z) for z in (-7.5,7.5)]
        dedo=taladros(dedo,perforaciones,1.65,26,Y)
        carro=taladros(carro,[(55,-8,z) for z in (-7.5,7.5)],1.5,16,Y)
        m.pieza(nombre,f"PI06{i}","Carro con alojamiento de tuerca antirrotación",carro,
                "Al 6061-T6","acero","Fresado, escariado y dos roscas M3")
        tuerca=caja((42.27,-7.8,-5.98),(11.46,15.6,11.96))
        tuerca=tuerca.cut(cilindro((X_HUSILLO,-7.9,0),4.1,15.8,Y))
        m.pieza(nombre,f"PI20{i}",f"Tuerca trapezoidal {'derecha' if s>0 else 'izquierda'}",
                tuerca,"Bronce CuSn12","arena","Tuerca cuadrada de sustitución; cavidad de rosca simplificada",
                masa=tuerca.Volume*8.8e-6)
        for j,z in enumerate(Z_GUIAS,1):
            casquillo=anillo((X_HUSILLO,-8,z),4.13,3.025,16,Y)
            m.pieza(nombre,f"PI21{i}{j}","Casquillo lineal Ø6/8,26 × 16",
                    casquillo,"Bronce CuSn12","arena","Montaje en carro; lubricación pendiente de validación",
                    masa=casquillo.Volume*8.8e-6,familia="CASQ-PIN-6")
        origen_reten=[(x,1.6*s,z) for x,z in ((tcp-12,-5),(tcp+15,5))]
        pies=[(x,3*s,z) for x,_,z in origen_reten]
        dedo=taladros(dedo,pies,1.32,7.1,Y*s)
        m.pieza(nombre,f"PI07{i}","Dedo acodado desmontable con dos orificios",
                dedo,"Al 6061-T6","naranja","Fresado y anodizado; tornillos transversales")
        y_pad=0 if s>0 else -3
        pad=caja((tcp-19,y_pad,-9),(41,3,18))
        ranuras=[caja((x,-.1 if s>0 else -.42,-9),(.72,.52,18)) for x in [tcp-16+5*i for i in range(8)]]
        pad=pad.cut(ranuras)
        pad=taladros(pad,origen_reten,1.1,1.55,Y*s)
        m.pieza(nombre,f"PI08{i}","Pastilla texturada desmontable de acero inoxidable 316L",
                pad,"Acero inoxidable 316L","metal","Fresado de ranuras y fijación desde el dorso",
                masa=pad.Volume*8.0e-6)
        for j,(x,y,z) in enumerate(origen_reten,1):
            m.pieza(nombre,f"PI23{i}{j}","Tornillo M2,5 de recambio de pastilla",
                    tornillo((x,y,z),Y*s,1.05,8.44,2.1,1.6),
                    "Acero","metal","Rosca ciega en la pastilla e instalación desde el dorso",
                    familia="AC-PIN-M25")
        for j,z in enumerate((-7.5,7.5),1):
            m.pieza(nombre,f"PI22{i}{j}","Tornillo M3 del dedo",
                    tornillo((55,5*s,z),Y*s,1.45,7.05,2.65,1.55),
                    "Acero","metal","Se desmonta por el lateral; sin acceso desde la zona de agarre",
                    familia="AC-PIN-M3")

    m.grupo("Carga","Bloque inerte de la misión","Brida",(tcp,0,0))
    m.pieza("Carga","Pieza","Bloque de 120 × 80 × 60 mm",caja((-30,-60,-40),(60,120,80)),
             "PETG","arena","Referencia fija de la tarea",0.06)
