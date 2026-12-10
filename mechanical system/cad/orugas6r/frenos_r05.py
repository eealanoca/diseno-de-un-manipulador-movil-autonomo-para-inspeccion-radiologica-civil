"""Frenos de discos secos aplicados por muelle, propuesta mecánica AETHER R05."""

from math import cos, radians, sin

from cad.fase7.ensamblaje import Part, V, Y, anillo, app, caja, cilindro
from cad.orugas6r.detalle_brazo import servicio
from cad.orugas6r.parametros_frenos_r05 import ENTREHIERRO_MM, FRENOS, especificacion


DENSIDAD_FORRO_KG_MM3 = 2.50e-6



def trasladar(forma, centro, eje):
    forma = forma.copy()
    forma.Placement = app.Placement(V(*centro),app.Rotation(Y,eje))*forma.Placement
    return forma


def disco(y,ro,ri,l):
    return anillo((0,y,0),ro,ri,l,Y)


def puntos_radio(r,inicio=0):
    return [(r*cos(radians(inicio+60*i)),r*sin(radians(inicio+60*i))) for i in range(6)]


def taladros_rectos(puntos,y,radio,ancho):
    return [cilindro((x,y,z),radio,ancho,Y) for x,z in puntos]


def huecos_rectos(forma,puntos,y,radio,ancho):
    return forma.cut(taladros_rectos(puntos,y,radio,ancho))


def fijar_soporte(m,id_,c,apoyo,boca,rc):
    """Extiende el apoyo existente; la nueva ala forma parte del soporte."""
    cuerpo=m.doc.getObject(c["base"])
    # Se inicia dentro del asiento del apoyo para una unión con volumen.
    ri=c["polos"][0]
    forma=disco(-.40,ri+5,ri,apoyo+.40)
    forma=forma.fuse(disco(apoyo-2.5,rc-.10,ri,2.5)).removeSplitter()
    if id_=="J5":
        # Un puente de sección cerrada enlaza el tubo de muñeca con el ala.
        refuerzo=caja((-13,-1.4,-13),(15,apoyo+1.3,26)).cut(
            cilindro((0,-1.5,0),ri,apoyo+1.5,Y))
        forma=forma.fuse(refuerzo).removeSplitter()
    forma=forma.cut(taladros_rectos(boca,apoyo-2.51,1.50,2.52))
    ala=trasladar(forma,c["centro"],Y)
    asiento={"J2":"AR06","J3":"AB3CE"}.get(id_)
    if asiento:
        ala=ala.cut(m.doc.getObject(asiento).Shape)
    cuerpo.Shape=cuerpo.Shape.fuse(ala).removeSplitter()
    servicio(cuerpo,cuerpo.Label.split(" · ",1)[1]+" con brida de freno",
             cuerpo.Proceso+"; transición mecanizada al soporte de reacción del freno")


def eje_y_cubo(m,id_,c,apoyo,fin):
    ejes={"J2":"AR07","J3":"AR13","J5":"AR22"}
    parte=m.doc.getObject(ejes[id_])
    inicio=c["centro"][1]
    r=c["eje"]
    extremo=inicio+apoyo
    eje=cilindro((0,c["fin_eje"]-.25,0),r,inicio+fin-c["fin_eje"]+.25,Y)
    if id_!="J5":
        # Ø29 en los dos tramos chaveteados, dejando intacta la pista Ø25.
        cubo_brazo, chaveta_original, y, largo, yc, lc = (
            ("AR08","AB2K",-67.,44.,-63.,36.) if id_=="J2"
            else ("AR14","AB3K",18.,40.,22.,32.)
        )
        cubo_brazo=m.doc.getObject(cubo_brazo)
        chaveta_original=m.doc.getObject(chaveta_original)
        r=14.5
        paso=cilindro((0,y,0),r+.04,largo,Y)
        eje_brazo=cilindro((0,y+.06,0),r,largo-.12,Y)
        chaveta=caja((r-3.5,yc,-4.),(7.,lc,8.))
        parte.Shape=parte.Shape.fuse(eje_brazo).cut(chaveta).removeSplitter()
        cubo_brazo.Shape=cubo_brazo.Shape.cut([paso,chaveta]).removeSplitter()
        chaveta_original.Shape=chaveta
        servicio(cubo_brazo,cubo_brazo.Label.split(" · ",1)[1],
                 cubo_brazo.Proceso+"; mandrinar Ø29 para la toma del freno")
        cuello=cilindro((0,extremo,0),r,fin-apoyo,Y)
        eje=eje.fuse(cuello).removeSplitter()
    parte.Shape=parte.Shape.fuse(eje).removeSplitter()
    servicio(parte,parte.Label.split(" · ",1)[1]+" y toma de freno",
             parte.Proceso+"; prolongación torneada con chavetero de seguridad")
    z_chaveta=4 if id_!="J5" else 2.5
    ancho=8 if id_!="J5" else 5
    altura=7 if id_!="J5" else 5
    raiz=r-altura/2
    forma_chaveta=caja((raiz,extremo+.5,-z_chaveta),(altura,fin-apoyo-1,ancho))
    parte.Shape=parte.Shape.cut(forma_chaveta)
    radio_cubo=c["polos"][0]-1.35
    cubo=anillo((0,extremo,0),radio_cubo,r+.04,fin-apoyo,Y).cut(forma_chaveta)
    # El dentado axial se representa por seis caras rectas integradas al cubo.
    r_lob=radio_cubo-.50
    lobulos=[cilindro((x,extremo,z),1.10,fin-apoyo,Y)
             for x,z in puntos_radio(r_lob)]
    cubo=cubo.fuse(lobulos).cut(forma_chaveta).removeSplitter()
    return cubo,forma_chaveta,radio_cubo,lobulos


def instalar_freno(m,junta,c):
    n=junta[-1]
    grande=junta!="J5"
    base=f"AF{n}"
    punto=c["centro"]
    d=punto[1]
    apoyo=c["retroceso"]
    rc=c["polos"][-1]+1.5
    ri=c["polos"][0]
    _,p1,p2,p3=c["polos"]
    freno=lambda id_,titulo,forma,material,color,proceso,masa=None: m.pieza(
        c["fijo"],base+id_,titulo,trasladar(forma,punto,Y),material,color,proceso,
        masa=masa, familia=f"FRENO_{junta}",retirable=True)
    rotor=lambda id_,titulo,forma,material,color,proceso,masa=None: m.pieza(
        c["movil"],base+id_,titulo,forma,material,color,proceso,
        masa=masa,familia=f"FRENO_{junta}",retirable=True)
    inicio_forros=apoyo+1.4
    disco_rotor=1.4 if grande else 1.0
    forro=.45
    ancho_rotor=disco_rotor+2*forro
    ancho_estator=1.4
    plato=inicio_forros+2*ancho_rotor+ancho_estator
    ancho_plato=2.4 if grande else 1.8
    cara_bobina=plato+ancho_plato+ENTREHIERRO_MM
    altura_bobina=10. if grande else 7.0
    tapa=cara_bobina+altura_bobina
    fin=plato+ancho_plato-.05
    cubo,llave,r_cubo,lobulos=eje_y_cubo(m,junta,c,apoyo,fin)
    rotor("C","Cubo estriado de arrastre del freno",cubo,"Acero","metal",
          "Cubo chaveteado, seis guías axiales y retén cerca del árbol")
    rotor("K","Chaveta de seguridad del cubo",llave,"Acero","metal",
          "Chaveta longitudinal ajustada de acero para servicio de emergencia")

    boca=puntos_radio(rc-1.8,30)
    fijar_soporte(m,junta,c,apoyo,boca,rc)
    # Los pasadores guían las placas sin transmitir el cierre al árbol.
    guias=puntos_radio(c["ro"]+2 if grande else 25.5)
    muelles=puntos_radio((p2+p3)/2,30)
    forpos=disco(apoyo,rc,ri,1.4)
    forpos=huecos_rectos(forpos,boca,apoyo-.01,1.50,1.42)
    # La inserción sin alimentación queda en contacto axial nominal.
    forpos=huecos_rectos(forpos,guias,apoyo-.01,1.30,1.42)
    freno("F","Plato fijo de reacción de discos",forpos,"Acero","acero",
          "Superficie rectificada y unión desmontable a la brida")

    for i,y in enumerate((inicio_forros,inicio_forros+ancho_rotor+ancho_estator),1):
        ranuras = [l.copy() for l in lobulos]
        portador=anillo((0,d+y+forro,0),c["ro"],r_cubo+.10,disco_rotor,Y).cut(ranuras+[llave])
        rotor(f"D{i}","Portaforro móvil estriado",portador,"Acero","acero",
              "Disco rectificado, guiado al cubo y libre para moverse axialmente")
        for j,h in enumerate((y,y+forro+disco_rotor),1):
            an=anillo((0,d+h,0),c["ro"],c["ri"],forro,Y)
            rotor(f"Z{i}{j}","Forro seco de fricción",an,"Conjunto","grafito",
                  "Material sinterizado con μ de diseño 0,25; cualificar desgaste y ambiente",
                  an.Volume*DENSIDAD_FORRO_KG_MM3)

    fijo1=disco(inicio_forros+ancho_rotor,rc-1.25,ri,ancho_estator)
    fijo1=huecos_rectos(fijo1,guias,inicio_forros+ancho_rotor-.05,1.42,ancho_estator+.10)
    freno("E","Disco intermedio solidario a los pasadores",fijo1,"Acero","acero",
          "Plato plano guiado axialmente; no gira con el árbol")
    armadura=disco(plato,rc-1.25,ri,ancho_plato)
    armadura=huecos_rectos(armadura,guias,plato-.05,1.42,ancho_plato+.10)
    freno("A","Armadura axial móvil por muelles",armadura,"Acero","acero",
          "Se aproxima al núcleo con 24 V; carrera útil de liberación 0,25 mm")

    núcleo=disco(cara_bobina,p3,ri,altura_bobina)
    núcleo=núcleo.cut(disco(cara_bobina-.05,p2,p1,altura_bobina-1.45))
    núcleo=huecos_rectos(núcleo,guias,cara_bobina-.05,1.42,altura_bobina+.1)
    r_muelle=3.2 if grande else 2.0
    núcleo=huecos_rectos(núcleo,muelles,cara_bobina-.05,r_muelle+.07,altura_bobina-1.8)
    freno("N","Núcleo anular de electroimán 24 V",núcleo,"Acero","acero",
          "Acero magnético, polos axiales y fondo de flujo; especificación de diseño")
    bobina=disco(cara_bobina+.05,p2-.15,p1+.15,altura_bobina-1.58)
    bobina=huecos_rectos(bobina,guias,cara_bobina-.05,1.42,altura_bobina+.10)
    if len(bobina.Solids)>1:
        m.permitir_multisolidos=getattr(m,"permitir_multisolidos",set())|{base+"B"}
    freno("B","Bobina anular de liberación",bobina,"Conjunto","peligro",
          "Bobinado sobre carrete aislante con factor de llenado representativo",
          especificacion()[junta]["masa_cobre_kg"])
    for i,(x,z) in enumerate(muelles,1):
        lugar=app.Placement(V(x,plato+ancho_plato,z),app.Rotation())
        muelle=disco(0,r_muelle,r_muelle*.65,altura_bobina-1.9)
        muelle.Placement=lugar*muelle.Placement
        freno(f"M{i}","Paquete precargado de muelles de platillo",muelle,"Acero","acero",
              "Envolvente anular de arandelas DIN 2093, precarga y tolerancias por ensayo",
              muelle.Volume*7.85e-6*.55)
    # Seis pasadores en la circunferencia de la placa. La geometría de pasos
    # evita dobles sólidos entre núcleo, disco intermedio y armadura.
    for i,(x,z) in enumerate(guias,1):
        pasador=cilindro((x,apoyo,z),1.28,tapa-apoyo-.1,Y)
        freno(f"G{i}","Pasador guía axial templado",pasador,"Acero","metal",
              "Ajuste en el plato fijo y holgura deslizante en armadura")
    escudo=disco(apoyo+.05,rc+1.0,rc+.10,tapa-apoyo+.5)
    escudo=escudo.fuse(disco(tapa,rc+1.0,ri+.15,1.3)).removeSplitter()
    freno("T","Guarda de polvo y tapa de revisión",escudo,"Al 6061-T6","grafito",
          "Envolvente seca con tapa; estanqueidad por calificar")
    for i,(x,z) in enumerate(boca,1):
        # Columna de montaje en la periferia que evita los polos.
        tornillo=cilindro((x,apoyo-2.45,z),1.48,3.65,Y)
        freno(f"U{i}","Espárrago M3 de plato fijo",tornillo,"Acero","metal",
              "Con precarga y control de aflojamiento; diámetro nominal")
    cable=caja((rc+.95,cara_bobina+.6,-2.8),(4.0,min(5.,altura_bobina-1.),5.6)).cut(escudo)
    freno("X","Pasacables para bobina y sensor de freno",cable,"Conjunto","cable",
          "Empalme protegido y reserva de testigo de aplicación",.008)
    return base


def instalar_frenos_r05(m):
    for junta,c in FRENOS.items():
        instalar_freno(m,junta,c)
    m.doc.recompute()
