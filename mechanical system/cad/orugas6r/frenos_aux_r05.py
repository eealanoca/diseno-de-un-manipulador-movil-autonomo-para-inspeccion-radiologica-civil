"""Frenos auxiliares de guillotina axial con dos caras de fricción."""

from math import cos, radians, sin

from cad.fase7.ensamblaje import Part, V, X, Z, anillo, app, cilindro
from cad.orugas6r.conjunto import HX, L2, D5, VERTICAL_GIRO

# Radio útil, fuerza mínima y par neto. La fuente de fuerza es un resorte
# precomprimido. Cada mordaza descarga al liberar el electroimán.
CONFIG_AUX = {
    "J1": (56.5, 120., 3.0),
    "J4": (29., 278., 4.0),
    "J6": (28., 145., 2.0),
}


def instalar_auxiliares_r05(m):
    instalar(m,"J1","Casco","Giro","AR02","SU04",
             (HX,0,VERTICAL_GIRO+12),(0,0,12),Z,52.,61.,-12.,7.5,5.)
    instalar(m,"J4","Codo","Rollo","AR19","AR18",
             (L2+5,0,0),(5,0,0),X,26.,32.,42.,6.,4.)
    instalar(m,"J6","Inclinacion","Brida","PI01","AR25",
             (D5+3,0,0),(3,0,0),X,25.,31.,165.,5.5,4.)
    m.doc.recompute()


def instalar(m,junta,fijo,movil,codigo_rotor,codigo_estator,origen,centro,eje,ri,ro,angulo,r_pod,retroceso):
    cod = "FA"+junta[-1]
    rotor = m.doc.getObject(codigo_rotor)
    rueda=anillo(centro,ro,ri-.22,1.2,eje)
    rotor.Shape=rotor.Shape.fuse(rueda).removeSplitter()
    radio,fuerza,_=CONFIG_AUX[junta]
    orientacion=app.Rotation(Z,eje)
    radial = orientacion.multVec(V(cos(radians(angulo)),sin(radians(angulo)),0))
    p = V(*origen)+radial*radio

    def axial(punto,r,l):
        return cilindro(tuple(punto),r,l,eje)

    def pieza(id_,titulo,forma,material="Acero",color="metal",detalle="",masa=None):
        return m.pieza(fijo,cod+id_,titulo,forma,material,color,detalle,masa,
                      familia="FRENO_"+junta,retirable=True)

    # El respaldo sale radialmente del disco y se extiende al cuerpo fijo.
    # Las caras de deslizamiento se mecanizan según radios, con juego continuo.
    radial_ext=V(*origen)+radial*(ro+2.5)
    posta=axial(radial_ext-eje*(retroceso+2.7),3.,retroceso+7.4)
    porta=axial(p-eje*retroceso,r_pod,2.1)
    fondo=axial(p+eje*3.2,r_pod,1.5)
    pie=axial(p-radial*4-eje*(retroceso+2.7),r_pod+1.,2.65)
    carcasa=posta.fuse([porta,fondo,pie]).removeSplitter()
    carcasa=carcasa.cut(axial(V(*origen)-eje*12,ri+.22,28))
    carcasa=carcasa.cut(axial(V(*origen)-eje*.09,ro+.22,1.38))
    material="Forro de freno seco"
    componentes=[]
    for id_,z in (("L",-.80),("R",1.37)):
        pad=axial(p+eje*z,r_pod*.78,.63)
        ventana=anillo(tuple(V(*origen)+eje*z),ro-.08,ri+.24,.63,eje)
        pad=pad.common(ventana)
        componentes.append(pad)
        pieza(id_,"Forro de fricción de "+junta,pad,material,"grafito",
              "Cara seca protegida; la dispersión de fricción requiere ensayo",
              pad.Volume*2.5e-6)
    bobina=axial(p+eje*2.05,r_pod*.65,1.1).cut(axial(V(*origen)-eje*12,ri+.22,28))
    pieza("E","Bobina de liberación 24 V y armadura "+junta,bobina,"Conjunto","cable",
          f"Envolvente de electroliberación, precarga {fuerza:g} N",.025)
    estator=m.doc.getObject(codigo_estator)
    cortes=[estator.Shape,*componentes,bobina]
    if junta=="J1":
        cortes.append(m.doc.JF05.Shape)
    carcasa=carcasa.cut(cortes).removeSplitter()
    if len(carcasa.Solids)>1:
        m.permitir_multisolidos=getattr(m,"permitir_multisolidos",set())|{cod+"C"}
    pieza("C","Soporte y puente fijo del freno "+junta,carcasa,detalle="Ménsula desmontable con reacción al estator")
