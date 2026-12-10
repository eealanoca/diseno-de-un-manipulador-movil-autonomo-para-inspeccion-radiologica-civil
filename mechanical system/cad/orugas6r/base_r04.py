"""Chasis, servicio y módulos de oruga alargados de AETHER R04."""

from math import sqrt

from cad.orugas6r.conjunto import (
    ALTURA_EJE, C, G, GY, P, V, X, Y, anillo, caja, cilindro, hexagonal,
    pieza_cuadrada_hueca,
)
from cad.orugas6r.detalle_base import cambiar, detallar_pedestal, detallar_traccion
from cad.orugas6r.geometria import CONFIG


def ampliar_casco(m):
    """Desplaza los registros motrices y prolonga las superficies de montaje."""
    avance = C - 126
    piso = G["piso_casco"]
    bolsillos = [caja((-C-46,y-3,piso-1),(97,69,8)) for y in (-133,73)]
    cambiar(m,"CH01",caja((-C-46,-134,piso),(344+avance,268,4)).cut(bolsillos))
    for lado, signo in (("I",1),("D",-1)):
        y = 73 if signo>0 else -133
        interior = y+1 if signo>0 else y-3
        ypared = 134 if signo>0 else -138
        cuna = caja((-C-46,y,17),(96,60,17)).cut(
            caja((-C-45.5,interior,20),(94.5,63,18)))
        cambiar(m,"CH02"+lado,cuna,"Copa inferior prolongada del motor")
        ventana = caja((-C-46,ypared,20),(94,4,94))
        pared = caja((-C-48,ypared,20),(348+avance,4,188)).cut(ventana)
        cambiar(m,"CH03"+lado,pared,"Costado de casco prolongado con registro")
        cambiar(m,"CH03T"+lado,ventana.cut(cilindro((-C,ypared,ALTURA_EJE),13,4,Y)))
        cambiar(m,"CH05"+lado,caja((-C-45,-133 if signo<0 else 119,193),(341+avance,14,10)))
    for nombre in ("CH07","CH08","CH091","CH092","EQ121","EQ122"):
        objeto = m.doc.getObject(nombre)
        forma = objeto.Shape.copy()
        forma.translate(V(-avance,0,0))
        cambiar(m,nombre,forma)
    cambiar(m,"TA01",caja((-C-46,-134,208),(168+avance,268,4)))
    traba = pieza_cuadrada_hueca((-C-44,-68,38),(13,136,9),2,eje=1)
    m.pieza("Casco","BC04T","Travesaño bajo el vano de batería",traba,
            "Al 6061-T6","metal","Perfil cerrado de 13 × 9 × 2, anclado al fondo de casco")


def tornillo_m5(origen,eje,largo):
    """Cabeza cilíndrica de Ø8,5 × 5 y hexágono de llave de 4 mm."""
    inicio=V(*origen)
    cabeza=cilindro(origen,4.25,5,eje).cut(
        hexagonal(tuple(inicio-.05*eje),4/sqrt(3),2.55,eje))
    return cabeza.fuse(cilindro(tuple(inicio+5*eje),2.5,largo,eje))


def ampliar_oruga(m,lado,signo):
    """Prolonga la portaejes y sostiene el ramal de suelo en seis ejes."""
    grupo = "Oruga"+lado
    soportes = (-35,28) if signo>0 else (29,-34)
    for i,y in enumerate(soportes,1):
        vano = caja((C-10.5,y,ALTURA_EJE-10.5),(25,6,21))
        asiento = cilindro((-C,y,ALTURA_EJE),11,6,Y)
        placa = caja((-C-28,y,43),(2*C+58,6,39)).cut(vano).cut(asiento)
        cambiar(m,f"TG06{lado}{i}",placa,"Larguero portaejes prolongado con ventana de tensado")
    # Cuatro ejes centrales se conservan. Los extremos acercan la reacción
    # de la zapata al centro del piñón sin invadir la zona de engrane.
    radio_rodillo = 11.5
    altura_rodillo = 12.65 + radio_rodillo
    for i,x in enumerate((-C+49,C-49),5):
        m.pieza(grupo,f"TG09{lado}{i}","Eje de rodillos de apoyo del extremo",
                cilindro((x,-33,altura_rodillo),6,66,Y),"Acero","acero",
                "Eje rectificado Ø12 con apoyo a ambos lados")
        for j,y in enumerate((-16,8),1):
            m.pieza(grupo,f"TG10{lado}{i}{j}","Rodillo soporte de ramal inferior",
                    anillo((x,y,altura_rodillo),radio_rodillo,6,8,Y),"Al 6061-T6","grafito",
                    "Rodillo Ø23, torneado y banda reemplazable")
        for j,y in enumerate(soportes,1):
            apoyo = caja((x-8,y,altura_rodillo),(16,6,43-altura_rodillo)).cut(
                cilindro((x,y,altura_rodillo),6,6,Y))
            m.pieza(grupo,f"TG11{lado}{i}{j}","Soporte lateral del rodillo extremo",apoyo,
                    "Al 6061-T6","acero","Alojamiento de eje y apoyo contra larguero")
    semilargo=C-20
    cambiar(m,"TG12"+lado,caja((-semilargo,-35,139),(2*semilargo,70,3)),
            "Guardabarros prolongado desmontable")
    for i,x in enumerate((-C+40,C-46),1):
        apoyo=m.doc.getObject(f"TG13{lado}{i}").Shape.copy()
        apoyo.translate(V(x-(-86,80)[i-1],0,0))
        cambiar(m,f"TG13{lado}{i}",apoyo)


def anclar_oruga(m,lado,signo):
    """Tres M5 pasantes por módulo con shims entre casco y placa interior."""
    grupo = "Oruga"+lado
    pared = m.doc.getObject("CH03"+lado)
    placa = m.doc.getObject(f"TG06{lado}1")
    interior = -35 if signo>0 else 29
    espesor = GY-35-138
    if not .5<=espesor<=3:
        raise ValueError("Se requiere redimensionar la interfaz lateral de la oruga")
    z = 74
    p = pared.Shape
    apoyo = placa.Shape
    for i,x in enumerate((-(C-53),C-38,0),1):
        y_pared = 134 if signo>0 else -138
        p = p.cut(cilindro((x,y_pared,z),2.65,4,Y))
        apoyo = apoyo.cut(cilindro((x,interior,z),2.65,6,Y))
        y_shim = -35-espesor if signo>0 else 35
        shim = caja((x-8,y_shim,65),(16,espesor,13)).cut(
            cilindro((x,y_shim,z),2.65,espesor,Y))
        nombre = f"TG14{lado}{i}"
        if i<3:
            cambiar(m,nombre,shim)
        else:
            m.pieza(grupo,nombre,"Suplemento de anclaje central del módulo",shim,
                    "Al 6061-T6","metal","Chapa calibrada con paso Ø5,3")
        eje = Y*(-signo)
        y_screw = -24*signo
        m.pieza(grupo,f"BC04{lado}P{i}","Tornillo pasante M5 de montaje de oruga",
                tornillo_m5((x,y_screw,z),eje,16),
                "Acero","metal","ISO 4762, 5 × 16, montaje exterior con par por calificar")
        asiento=(x,134*signo,z)
        tuerca=hexagonal(asiento,4.5,4,eje).cut(cilindro(asiento,2.5,4,eje))
        m.pieza("Casco",f"BC04{lado}N{i}","Tuerca hexagonal interior M5 de anclaje",
                tuerca,"Acero","metal","Retención mecánica y acceso con tapas de casco abiertas")
    cambiar(m,pared.Name,p)
    cambiar(m,placa.Name,apoyo)


def registrar_reservas_traccion(m,lado):
    avance=C-126
    ids=("08" if lado=="I" else "09","11"+lado)
    for reserva in m.reservas:
        if reserva["id"] not in ids:
            continue
        x,y,z=reserva["origen_mm"]
        origen=(x-avance,y,z)
        reserva["origen_mm"]=origen
        m.doc.getObject("RV"+reserva["id"]).Shape=caja(origen,reserva["dimensiones_mm"])


def detallar_cuna_r04(m):
    """Añade apoyo secundario bajo el portacarga en la postura de traslado."""
    m.doc.recompute()
    carga=m.formas(lambda f:f.objeto.Name=="Pieza")["Pieza"].BoundBox
    cara_asiento=carga.ZMin-3
    raiz=174
    x_columna=(carga.XMin+carga.XMax)/2+3
    x_fin=x_columna+15
    z_perfil=185
    espesor_perfil=16
    mamparo=m.doc.CH06.Shape
    for lado,signo in (("I",1),("D",-1)):
        y=(91 if signo>0 else -105)
        placa=caja((raiz,77 if signo>0 else -109,174),(5,32,34))
        agujeros=[(raiz,82*signo,z) for z in (179,202)]
        for x0,y0,z0 in agujeros:
            placa=placa.cut(cilindro((x0,y0,z0),2.65,5,X))
            mamparo=mamparo.cut(cilindro((x0-4,y0,z0),2.65,4,X))
        m.pieza("Casco","CU04"+lado+"A","Placa desmontable de cuna secundaria",placa,
                "Al 6061-T6","metal","Mecanizado. Acceso exterior por frente",retirable=True)
        perfil=pieza_cuadrada_hueca((raiz+5,y,z_perfil),(x_fin-raiz-5,14,espesor_perfil),2)
        m.pieza("Casco","CU04"+lado+"B","Larguero voladizo de cuna secundaria",perfil,
                "Al 6061-T6","naranja","Perfil hueco de 14 × 16 × 2 soldado a la placa")
        poste=pieza_cuadrada_hueca((x_columna,y,z_perfil+espesor_perfil),
                                  (15,14,cara_asiento-4-z_perfil-espesor_perfil),2,eje=2)
        m.pieza("Casco","CU04"+lado+"C","Pie lateral de cuna secundaria",poste,
                "Al 6061-T6","naranja","Perfil cerrado. Montaje fuera de las cámaras delanteras")
        ancho=66
        apoyo=caja((carga.XMin+15,y+14-ancho if signo>0 else y,cara_asiento-4),
                   (carga.XLength-22,ancho,4))
        m.pieza("Casco","CU04"+lado+"D","Asiento secundario del portacarga",apoyo,
                "Al 6061-T6","metal","Dos apoyos libres de contacto en traslación nominal")
        for i,(x0,y0,z0) in enumerate(agujeros,1):
            torn=tornillo_m5((x0+10,y0,z0),-X,14)
            m.pieza("Casco",f"CU04{lado}P{i}","Tornillo de montaje M5 de cuna secundaria",torn,
                    "Acero","metal","Montaje desmontable y acceso exterior")
            asiento=(x0-4,y0,z0)
            tuerca=hexagonal(asiento,4.5,4,-X).cut(cilindro(asiento,2.5,4,-X))
            m.pieza("Casco",f"CU04{lado}N{i}","Tuerca interior M5 de cuna secundaria",tuerca,
                    "Acero","metal","Retención interior por la tapa delantera")
    cambiar(m,"CH06",mamparo)
    m.doc.recompute()


def detallar_base_r04(m):
    """Instala los apoyos y conserva la interfaz de potencia y extracción R03."""
    semieje_x,semieje_y=CONFIG["maniobra_r04"]["semi_apoyo_m"]
    limite_x = C-P/2+6.2
    if C<=126 or not (0<1000*semieje_x<=limite_x and 0<1000*semieje_y<=GY):
        raise ValueError("La geometría de orugas incumple el polígono de apoyo R04")
    ampliar_casco(m)
    for lado,signo in (("I",1),("D",-1)):
        ampliar_oruga(m,lado,signo)
        detallar_traccion(m,lado,signo)
        registrar_reservas_traccion(m,lado)
        anclar_oruga(m,lado,signo)
    detallar_pedestal(m)
    m.doc.recompute()
