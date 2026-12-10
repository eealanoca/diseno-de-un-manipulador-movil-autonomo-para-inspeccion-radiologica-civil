"""Bloqueo positivo de la pinza R05, cerrado por resorte y liberación a 24 V."""

from math import cos, hypot, pi, sin, sqrt

from cad.orugas6r.geometria import PINZA_R03


INDICES = 12
RADIO_INDICE_MM = 7.25
RADIO_ORIFICIO_MM = 1.375
RADIO_PASADOR_MM = 1.25
ESPESOR_DISCO_MM = 4.20
Y_DISCO_MM = 8.35
RADIO_DISCO_MM = 9.80
Y_GUIA_MM = 13.0
Y_PUNTA_MM = 10.20
CARRERA_MM = 3.10
PAR_COMPROBACION_N_M = 1.20
FUERZA_AXIAL_COMPROBACION_N = 150.0
PASO_HUSILLO = PINZA_R03["paso_husillo_mm"]
FUENTE_SOLENOIDE = "https://www.kendrion.com/en/productfinder/group/product/linear-solenoids/h1686-r-f-24v-dc-100-ed"
FUENTE_ACERO = ("https://www.carpentertechnology.com/hubfs/7407324/Material%20Saftey%20Data%20Sheets/"
                "Custom%20630%20%2817-4%20PH%29.pdf#page=6")


def instalar_seguro_pinza_r05(m):
    """Enclava el giro del husillo en el índice de cierre de 120 mm."""
    from cad.fase7.ensamblaje import X, Y, Z, anillo, caja, cilindro
    from cad.orugas6r.detalle_pinza import X_HUSILLO, tornillo

    m.celda(12,"SeguroPinzaLiberado","0","0 = pasador insertado por resorte, 1 = liberado con 24 V")
    x = X_HUSILLO
    pin_x = x-RADIO_INDICE_MM
    actuador_x = 28.0
    inox = "Acero inoxidable 17-4PH H1025"

    def fijar(id_,titulo,forma,material="Al 6061-T6",color="metal",proceso="Mecanizado",
              masa=None,retirable=False):
        if material==inox and masa is None:
            masa=forma.Volume*7.8e-6
        return m.pieza("Brida",id_,titulo,forma,material,color,proceso,masa,retirable=retirable)

    def movible(*datos,**opciones):
        objeto=fijar(*datos,**opciones)
        objeto.setExpression("Placement.Base.y",f"Parametros.SeguroPinzaLiberado * {CARRERA_MM} mm")
        return objeto

    # Cubo pasante con pasador transversal separado de la pista de índices.
    agujeros=[cilindro((x+RADIO_INDICE_MM*cos(2*pi*i/INDICES),Y_DISCO_MM-.02,
                         RADIO_INDICE_MM*sin(2*pi*i/INDICES)),RADIO_ORIFICIO_MM,
                         ESPESOR_DISCO_MM+.04,Y) for i in range(INDICES)]
    disco=anillo((x,Y_DISCO_MM,0),RADIO_DISCO_MM,4.03,ESPESOR_DISCO_MM,Y)
    cubo=anillo((x,5.30,0),5.85,4.03,3.16,Y)
    perforacion=cilindro((x,6.68,-6.0),1.24,12.0,Z)
    disco=disco.fuse(cubo).cut([*agujeros,perforacion]).removeSplitter()
    m.doc.PI053.Shape=m.doc.PI053.Shape.cut(perforacion)
    fijar("PS01","Disco de 12 índices con cubo pasante",disco,inox,"acero",
          "Escariar 12 alojamientos Ø2,75 sobre círculo primitivo Ø14,5 y pasador de cubo Ø2,4",retirable=True)
    fijar("PS02","Pasador de arrastre de cubo y husillo",
          cilindro((x,6.68,-5.65),1.20,11.30,Z),inox,"acero",
          "Asegurar axialmente dentro del diámetro del cubo, orificio en el tramo liso",retirable=True)

    # Ménsula atornillada al travesaño. El buje recibe el cortante del pestillo.
    chapa=caja((24.0,15.05,14.0),(18.5,32.95,4.0))
    costilla=caja((38.0,13.0,1.50),(4.5,6.20,13.0))
    alojamiento=cilindro((pin_x,Y_GUIA_MM,0),2.95,6.20,Y)
    costado=caja((24.0,29.0,8.80),(9.50,19.0,5.60))
    guia=caja((22.5,26.0,7.9),(11.0,26.0,1.0))
    hueco_buje=cilindro((pin_x,Y_GUIA_MM-.03,0),2.38,6.26,Y)
    placa=chapa.fuse([costilla,alojamiento,costado,guia]).cut(hueco_buje).removeSplitter()
    for i,y in enumerate((22.0,43.0),1):
        corte=cilindro((39.5,y,13.95),1.32,8.1,Z)
        placa=placa.cut(corte)
        m.doc.PI09.Shape=m.doc.PI09.Shape.cut(corte)
        fijar(f"PS04{i}","Tornillo pasante M2,5 de la ménsula",
              tornillo((39.5,y,14.20),Z,1.19,7.8,2.25,2.0),"Acero",
              proceso="Fijación a travesaño PI09, rosca nominal omitida",retirable=True)
    casquillo=anillo((pin_x,Y_GUIA_MM,0),2.36,1.33,6.20,Y)
    fijar("PS05","Casquillo guía del pestillo axial",casquillo,"Bronce CuSn12","arena",
          "Montaje en la ménsula, escariar Ø2,66",masa=casquillo.Volume*8.8e-6)

    # El H1686 representado por su envolvente abierta y eje separado solo retira el pasador.
    cuerpo=caja((actuador_x-9.5,27.0,-8.0),(19,31,16))
    cuerpo=cuerpo.cut(cilindro((actuador_x,26.95,0),2.20,31.1,Y))
    cuerpo=cuerpo.cut(caja((22.45,26.,7.85),(11.1,26.1,1.05)))
    abrazadera=caja((actuador_x-10.5,35.0,-9.0),(21,8,17.0)).cut(
        caja((actuador_x-9.55,34.95,-8.05),(19.10,8.1,16.1)))
    ala=caja((33.55,35.0,8.35),(4.95,8.,3.25))
    nervio=caja((37.60,35.0,7.80),(.90,8.,.80))
    abrazadera=abrazadera.fuse([ala,nervio]).removeSplitter()
    for i,y in enumerate((37.0,41.5),1):
        corte=cilindro((29.98,y,9.95),1.03,8.56,X)
        placa=placa.cut(corte)
        abrazadera=abrazadera.cut(corte)
        fijar(f"PS12{i}","Tornillo M2 de la abrazadera",tornillo((30.05,y,9.95),X,.92,8.45,1.65,1.60),
              "Acero",proceso="Montaje lateral de abrazadera a la ménsula",retirable=True)
    fijar("PS03","Ménsula y apoyo del casquillo del pasador",placa,
          proceso="Fresar de bloque o chapa plegada con escuadra atornillada")
    fijar("PS06","Kendrion H1686-R, envolvente 24 V y resorte de retorno",cuerpo,"Conjunto","azul",
          "Liberación eléctrica 4 mm nominal, representar cuerpo por ficha",masa=.048,retirable=True)
    fijar("PS07","Abrazadera desmontable del solenoide",abrazadera,
          proceso="Fleje de aluminio con ajuste desde el lateral, fijación solidaria a PS03",retirable=True)
    cruz=caja((actuador_x-2.5,19.45,-2.3),(pin_x-actuador_x+4.8,3.0,4.6))
    pasador=cilindro((pin_x,Y_PUNTA_MM,0),RADIO_PASADOR_MM,19.5-Y_PUNTA_MM,Y)
    movible("PS08","Pestillo axial y cruceta de accionamiento",pasador.fuse(cruz).removeSplitter(),inox,
             proceso="Ø2,5 rectificado, 2,35 mm de entrada nominal. Retirar 3,1 mm antes de mover las mordazas")
    movible("PS09","Émbolo del solenoide con retorno integrado",
             cilindro((actuador_x,22.45,0),2.0,13.0,Y),"Conjunto","acero",
             "Movimiento de tracción en +Y. Sin energía presiona el pestillo hacia el disco",masa=.014)
    fijar("PS10","Detector de posición insertada",caja((24.0,17.0,4.0),(7.,6.,5.)),"Conjunto","grafito",
          "Reserva de sensor sin contacto. Inhibir el permiso de elevación sin confirmación",masa=.003)
    fijar("PS11","Detector de posición retirada",caja((24.0,21.0,-8.0),(7.,5.8,5.)),"Conjunto","grafito",
          "Reserva de sensor sin contacto. Liberar solo con apoyo confirmado",masa=.003)
    m.doc.recompute()


def parametros_seguro_pinza_r05():
    """Bases de cálculo del bloqueo con dos estados y carga soportada antes de liberar."""
    f=PAR_COMPROBACION_N_M*1000/RADIO_INDICE_MM
    d=2*RADIO_PASADOR_MM
    a=pi*d*d/4
    radio_pista=RADIO_INDICE_MM
    paso_vecino=2*radio_pista*sin(pi/INDICES)-2*RADIO_ORIFICIO_MM
    ligamento=min(paso_vecino,RADIO_DISCO_MM-radio_pista-RADIO_ORIFICIO_MM)
    voladizo=Y_GUIA_MM-(Y_PUNTA_MM+Y_DISCO_MM+ESPESOR_DISCO_MM)/2
    tensiones={
        "pasador_en_flexion_y_corte":hypot(32*f*voladizo/(pi*d**3),sqrt(3)*4*f/(3*a)),
        "pista_en_seccion_neta":sqrt(3)*f/(ligamento*ESPESOR_DISCO_MM),
        "pasador_cubo_doble_cortante":sqrt(3)*PAR_COMPROBACION_N_M*1000/(3.0*2*pi*1.2**2),
    }
    limite=725.0  # Valor de aceptación conservador, a certificar en el lote seleccionado.
    holgura_indice=2*PASO_HUSILLO*(2*(RADIO_ORIFICIO_MM-RADIO_PASADOR_MM)/RADIO_INDICE_MM)/(2*pi)
    return {
        "principio":"Pasador axial en disco conectado al husillo por pasador transversal. Bloqueado y confirmado antes de elevar.",
        "indices":INDICES,
        "masa_objeto_kg":2.0,
        "par_comprobacion_Nm":PAR_COMPROBACION_N_M,
        "par_motor_detenido_extrapolado_husillo_Nm":7.9*.0980665*1.5,
        "par_retroceso_sin_friccion_Nm":FUERZA_AXIAL_COMPROBACION_N*PASO_HUSILLO*.001/(2*pi),
        "fuerza_tangencial_pasador_N":f,
        "fluencia_adoptada_MPa":limite,
        "tensiones_MPa":tensiones,
        "factor_fluencia_minimo":limite/max(tensiones.values()),
        "apertura_por_juego_enclavado_mm":holgura_indice,
        "paso_indice_luz_total_mm":2*PASO_HUSILLO/INDICES,
        "insercion_nominal_mm":Y_DISCO_MM+ESPESOR_DISCO_MM-Y_PUNTA_MM,
        "carrera_retirada_mm":CARRERA_MM,
        "condicion_liberacion":"Base detenida, herramienta en descarga apoyada, dos estados observados y autorización explícita. Alimentación y confirmación de retirada habilitan abrir.",
        "retardo_enganche_s":None,
        "nota_retardo":"El caso cargado inicia con pestillo mecánicamente insertado. La distancia de un paso no garantiza captura de un disco en giro.",
        "fuentes":{"solenoide":FUENTE_SOLENOIDE,"acero":FUENTE_ACERO,
                   "motor":"https://www.pololu.com/product/5703/specs"},
    }
