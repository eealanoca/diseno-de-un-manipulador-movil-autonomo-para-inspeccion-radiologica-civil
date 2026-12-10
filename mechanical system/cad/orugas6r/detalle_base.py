"""Montajes de tracción y pedestal con apoyos independientes y fijaciones."""

from math import cos, pi, sin
from cad.orugas6r.conjunto import ALTURA_EJE, C, HX, V, X, Y, Z, anillo, app, caja, cilindro, hexagonal, perforar


def puntos_axiales(centro, radio, plano, cantidad, fase=0):
    x,z=centro
    return [(x+radio*cos(fase+2*pi*i/cantidad),plano,z+radio*sin(fase+2*pi*i/cantidad))
            for i in range(cantidad)]


def tornillo(origen,cabeza,espiga,largo,altura,eje):
    x,y,z=origen
    salida=V(x,y,z)+eje*altura
    cabeza=cilindro(origen,cabeza,altura,eje)
    broca=hexagonal(tuple(V(x,y,z)-eje*.1),espiga*.72,altura*.65,eje)
    return cabeza.cut(broca).fuse(cilindro(tuple(salida),espiga,largo,eje))


def cambiar(m,nombre,forma,titulo=None,masa=None):
    objeto=m.doc.getObject(nombre)
    objeto.Shape=forma
    if titulo:
        objeto.Label=f"{nombre} · {titulo}"
    if masa is not None:
        objeto.MasaNominalKg=masa
        for fila in m.items:
            if fila.objeto.Name==nombre:
                fila.masa_nominal=masa
                break
    return objeto


def detallar_traccion(m,lado,signo):
    grupo="Oruga"+lado
    p=lambda id,*a,**kw:m.pieza(grupo,f"TR{lado}{id}",*a,**kw)
    cx,cz=-C,ALTURA_EJE

    def y(inicio,largo=0):
        return inicio if signo>0 else -inicio-largo

    def axial(inicio,radio,largo):
        return cilindro((cx,y(inicio,largo),cz),radio,largo,Y)

    def tubular(inicio,ext,int_,largo):
        return (anillo((cx,y(inicio,largo),cz),ext,int_,largo,Y)
                if int_ else axial(inicio,ext,largo))

    def taladros(inicio,largo,radio,n,fase=0):
        return puntos_axiales((cx,cz),radio,y(inicio,largo),n,fase)

    # Cara de salida en y=-48 mm en la oruga izquierda. El actuador se
    # retira hacia el registro y el cartucho conserva los dos apoyos.
    cara=-53
    estator=cara-50.25
    agujeros_salida=taladros(cara,5,12.5,6)
    fijo=tubular(estator,44.5,0,50.25)
    # Los dos patrones son distintos. Los taladros del frente pertenecen al rotor.
    fijo=perforar(fijo,taladros(cara-7,7,12.5,6),1.52,7,Y)
    fijo=perforar(fijo,taladros(estator,4,41.5,8),1.6,4,Y)
    cambiar(m,"TG01"+lado,fijo,"AK70-10 · sólido para masa y colisión",.621)
    grupo_y=m.grupos[grupo].Placement.Base.y
    if signo>0:
        copa=m.doc.CH02I.Shape
        vano=axial(estator-.02,44.6,50.26)
        vano.translate(V(0,grupo_y,0))
        cambiar(m,"CH02I",copa.cut(vano))
    conector=caja((cx-10,y(estator-14,14),77),(20,14,12))
    cambiar(m,"TG16"+lado,conector)
    for reserva in m.reservas:
        if reserva["id"] in (("08" if signo>0 else "09"),"11"+lado):
            if reserva["id"].startswith("11"):
                reserva["origen_mm"]=(-144,y(estator-26,26),72)
                reserva["dimensiones_mm"]=(36,26,24)
            else:
                reserva["origen_mm"]=(-172,66 if signo>0 else -134,20)
                reserva["dimensiones_mm"]=(92,68,93)
            m.doc.getObject("RV"+reserva["id"]).Shape=caja(reserva["origen_mm"],reserva["dimensiones_mm"])

    rotor=tubular(cara,18,0,5)
    rotor=perforar(rotor,agujeros_salida,1.65,5,Y).cut(axial(cara+1,10,4))
    rotor=perforar(rotor,taladros(cara+3.15,1.85,12.5,6),2.86,1.85,Y)
    p("01","Adaptador de salida · piloto y seis pasos M3",rotor,
      "Acero","metal","Torneado. Cara frontal AK70: PCD 25 mm")
    # Sustituye el eje ficticio del R02 por un eje escalonado y chaveteado.
    eje=axial(cara+5,10,-24-(cara+5)).fuse(axial(-24,11,48)).fuse(axial(24,10,23))
    para_chaveta=[caja((cx+8,y(inicio,5),cz-1.55),(5.2,5,3.10)) for inicio in (-24,19)]
    cambiar(m,"TG02"+lado,eje.cut(para_chaveta),"Eje escalonado Ø20/22 con dos chaveteros")
    for i,inicio in enumerate((-24,19),1):
        cajeado=caja((cx+8,y(inicio,5),cz-1.55),(5.2,5,3.1))
        id_=f"TG03{lado}{i if signo>0 else 3-i}"
        cambiar(m,id_,m.doc.getObject(id_).Shape.cut(cajeado))
        p(f"02{i}","Chaveta de flanco 3 × 5",caja((cx+8,y(inicio,5),cz-1.5),(4.8,5,3)),
          "Acero","metal","Chaveta de montaje")
    inicio=-19
    p("03","Casquillo separador de los piñones dobles",tubular(inicio,14,11,38),
      "Acero","acero","Torneado y rectificado de caras")

    for i,(lado_soporte,inicio) in enumerate(((1,-47),(2,34)),1):
        # y() refleja en espejo las dos placas de soporte de cada oruga.
        soporte=m.doc.getObject(f"TG06{lado}{lado_soporte}")
        placa=soporte.Shape
        cambiar(m,soporte.Name,placa)
        p(f"04{i}","Cartucho revisable para rodamiento",tubular(inicio,23.1,21,12),
          "Acero","acero","Torneado. Alojamiento nominal Ø42")
        p(f"05{i}","Aro exterior del 6004",tubular(inicio,21,18,12),
          "Acero","acero","Rodamiento de referencia 6004-2Z, 20 × 42 × 12")
        p(f"06{i}","Aro interior del 6004",tubular(inicio,13,10,12),
          "Acero","metal","Apoyo independiente del actuador")
        p(f"07{i}","Blindaje metálico del rodamiento",tubular(inicio+1,17.9,13.15,1),
          "Acero","grafito","Escudo de referencia. Mantener holgura axial")

    p("08","Anillo de apoyo de salida",tubular(46,13,10,1),"Acero","metal","Asiento axial desmontable")
    p("09","Tapa terminal del eje",axial(47,12,1),"Acero","metal","Tapa de retención atornillada")

    # Los cuatro tirantes unen placa trasera y registro fijo. Ambos quedan
    # desmontables al sacar el conjunto sin arrastrar los piñones.
    anclajes=[(cx+47*cos(t*pi/180),y(estator-4,4),cz+47*sin(t*pi/180))
              for t in (38,73,107,142)]
    soporte=tubular(estator-4,51,35,4)
    soporte=soporte.cut(caja((cx-52,y(estator-4,4),cz-52),(104,4,53)))
    soporte=soporte.cut(caja((cx-52,y(estator-4,4),cz-52),(7,4,104)))
    soporte=perforar(soporte,anclajes+taladros(estator-4,4,41.5,4),2.1,4,Y)
    p("10","Placa de apoyo, salida de arnés y cuatro tirantes",soporte,
      "Al 6061-T6","acero","Fresado. Reserva de adaptación al patrón de estator")
    pared=m.doc.getObject("CH03T"+lado)
    ypared=134 if signo>0 else -138
    paso_registro=[(x,ypared,z) for x,_,z in anclajes]
    base_pared=m.doc.getObject("CH03"+lado)
    cambiar(m,base_pared.Name,perforar(base_pared.Shape,paso_registro,2.15,4,Y))
    cambiar(m,pared.Name,perforar(pared.Shape,paso_registro,2.15,4,Y).cut(cilindro((cx,ypared,cz),23.2,4,Y)),
            "Registro desmontable con pasos de eje y tirantes")
    for i,(x,_,z) in enumerate(anclajes,1):
        p(f"11{i}","Tirante de unión M4",cilindro((x,y(estator-7,-36-(estator-7)),z),2,-36-(estator-7),Y),
          "Acero","metal","Espárrago roscado en extremos")
        cara_tuerca=-36 if signo>0 else 36
        ej=Y if signo>0 else -Y
        c=(x,cara_tuerca,z)
        tuerca=hexagonal(c,3.3,2.6,ej).cut(cilindro(c,2,2.6,ej))
        p(f"12{i}","Tuerca exterior M4 del registro",tuerca,
          "Acero","metal","Tuerca hexagonal; bloqueo mecánico")
    for i,(x,_,z) in enumerate(agujeros_salida,1):
        cara_tornillo=cara+5
        inicio=(x,cara_tornillo*signo,z)
        p(f"13{i}","Tornillo M3 en el rotor",tornillo(inicio,2.7,1.5,6,1.8,Y*(-signo)),
          "Acero","metal","ISO 4762. Longitud efectiva por cerrar con proveedor")


def detallar_pedestal(m):
    p=lambda id,*a,**kw:m.pieza("Casco",f"JF{id}",*a,**kw)
    q=lambda id,*a,**kw:m.pieza("Giro",f"JG{id}",*a,**kw)
    base=HX
    # Referencia RA 7008: diámetro 70/86, sección axial 8.
    cambiar(m,"SU06",anillo((base,0,333.25),49,43,8),"Porta-rodamiento fijo del pedestal")
    p("01","Aro exterior RA 7008",anillo((base,0,333.25),43,39.1,8),
      "Acero","acero","Rodamiento de rodillos cruzados, Ø70/86 × 8")
    q("01","Aro interior RA 7008",anillo((0,0,-.75),38.5,35,8),
      "Acero","metal","Aro solidario a la salida, cota de montaje")
    for i in range(16):
        t=2*pi*i/16
        q(f"02{i:02}","Rodillo del cojinete de giro",cilindro((38.8*cos(t),38.8*sin(t),2.2),.25,2.8),
          "Acero","metal","Representación de espacio entre aros")
    p("03","Aro inferior de soporte del cojinete",anillo((base,0,331.25),55,44.6,2),
      "Acero","grafito","Torneado con hombro de apoyo")
    for i,t in enumerate((pi/4,3*pi/4,5*pi/4,7*pi/4),1):
        x=base+48*cos(t)
        y=48*sin(t)
        s=cilindro((x,y,281),2.8,50.25).cut(m.doc.SU04.Shape)
        p(f"04{i}","Pilar exterior de reacción del pedestal",s,
          "Acero","metal","Pilar y anclaje fijados en el plato")
    arriba=anillo((base,0,341.25),55,40.6,2.4)
    p("05","Retén superior del aro fijo",arriba,"Acero","metal","Retención axial desmontable")
    rotor=anillo((0,0,-.75),35,9,8.75)
    holes=[(12.5*cos(i*pi/3),12.5*sin(i*pi/3),-.75) for i in range(6)]
    rotor=perforar(rotor,holes,1.65,8.75)
    rotor=perforar(rotor,[(x,y,4.9) for x,y,_ in holes],2.9,3.1)
    cambiar(m,"AR01",rotor,"Cubo de salida y registro del aro interior")
    for i,(x,y,_) in enumerate(holes,1):
        q(f"03{i}","Tornillo M3 de salida del pedestal",tornillo((x,y,7.9),2.7,1.5,7,3,-Z),
          "Acero","metal","Salida AK70 nominal PCD 25")
    # Alivio circunferencial para que la tapa fija no roce el plato móvil.
    cambiar(m,"AR02",m.doc.AR02.Shape.cut(anillo((0,0,8),57,40.35,1.8)))
    # Registrar el cuerpo comercial sin pasante axial inexistente.
    cuerpo=cilindro((base,0,283),44.5,50.25).cut(anillo((base,0,329.25),14.1,10.85,4.01))
    cambiar(m,"SU05",cuerpo,"AK70-10 · sólido para masa y colisión",.621)
    m.doc.SU05.Proceso="Motor planetario. Arrastre por la cara de salida; el arnés va por bandeja lateral"
    pasa=caja((base-9,46,310),(18,12,3))
    p("06","Bandeja lateral del lazo de J1",pasa,"Al 6061-T6","metal",
      "Alivio de giro y retención de arnés. Ajustar curvatura en prototipo")
