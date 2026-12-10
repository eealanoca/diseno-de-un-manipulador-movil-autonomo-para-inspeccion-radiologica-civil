"""Soporte frontal de percepción y comprobación de rayos en los sólidos de R05."""

from math import cos, radians, sin

from cad.fase7.ensamblaje import Part, V, X, Y, Z, app, caja, cilindro
from cad.orugas6r.detalle_base import cambiar
from cad.orugas6r.detalle_pinza import tornillo
from cad.orugas6r.geometria import CONFIG

LIDAR_X, LIDAR_Z = 236., 172.
CAMARA_X, CAMARA_Z = 218., 150.
PITCH_CAMARA = 12.
LIDAR_FUENTE = "https://www.hokuyo-aut.jp/dl/UST-10LX_Specification.pdf"
CAMARA_FUENTE = "https://checkout.luxonis.com/products/oak-d-lite-1"


def instalar_sensores_r05(m):
    """Modela las envolventes publicadas y una bandeja extraíble de aluminio."""
    m.doc.recompute()
    m.doc.EQ10.MaterialNominal = "Conjunto"
    carcasa = caja((LIDAR_X-25,-25,LIDAR_Z),(50,50,52))
    ventana = caja((LIDAR_X-25,-25,LIDAR_Z+52),(50,50,18))
    cambiar(m,"EQ10",carcasa,"Hokuyo UST-10LX · cuerpo del escáner 2D",.115)
    m.doc.EQ10.Proceso = "Envolvente publicada · Ethernet 100BASE-TX, 24 V, 25 ms por giro"
    m.pieza("Equipos","NV01","Ventana 270 grados del LiDAR",ventana,"Conjunto","grafito",
            "Representación envolvente. Conservar sector óptico libre",.015)

    marco = app.Placement(V(CAMARA_X,0,CAMARA_Z),app.Rotation(Y,PITCH_CAMARA))
    def colocar(forma):
        forma.Placement = marco*forma.Placement
        return forma

    camara = colocar(caja((-8.75,-45.5,-14),(15.7,91,28)))
    cristal = colocar(caja((6.95,-45.5,-14),(1.8,91,28)))
    cambiar(m,"EQ111",camara,"Luxonis OAK-D Lite · cuerpo de cámara estereoscópica",.055)
    cambiar(m,"EQ112",cristal,"Cristal frontal y ventanas ópticas OAK-D Lite",.006)
    m.doc.EQ111.Proceso = "Foco fijo, USB 3, inclinación 12 grados hacia el piso; envolvente comercial"

    placa = caja((174,-28,170),(88,56,2))
    placa = placa.cut(caja((178,-4,170),(28,8,2)))
    for i,x in enumerate((LIDAR_X-13,LIDAR_X+13),1):
        for lado,y in enumerate((-13,13),1):
            placa = placa.cut(cilindro((x,y,170),1.65,2,Z))
            cuerpo=m.doc.EQ10.Shape
            m.doc.EQ10.Shape=cuerpo.cut(cilindro((x,y,172),1.55,3,Z))
            soporte = tornillo((x,y,175),-Z,1.43,4.98,2.55,2.4)
            placa = placa.cut(soporte)
            m.pieza("Casco",f"NV02{i}{lado}","Sujeción inferior M3 del detector",soporte,
                    "Acero","metal","Patrón nominal de anclaje; cotejar plano de proveedor.")
    m.pieza("Casco","NV02","Bandeja extraíble y disipadora frontal",placa,
            "Al 6061-T6","metal","Puente térmico al mamparo y ranura para Ethernet y alimentación.")

    mamparo = m.doc.CH06.Shape
    travesano = caja((174,-28,177),(4,56,27))
    for j,y in enumerate((-20,20),1):
        punto=(170,y,193)
        hueco=cilindro(punto,2.25,8,X)
        mamparo=mamparo.cut(hueco)
        travesano=travesano.cut(hueco)
        m.pieza("Casco",f"NV03{j}","Tornillo M4 del registro de sensores",
                tornillo(punto,X,1.94,8,3.45,3.5),"Acero","metal",
                "Extraíble desde delante tras desconectar las dos señales")
        m.pieza("Casco",f"NV04{j}","Nervio vertical portabandeja",
                caja((174,y-3,172),(15,6,5)),"Al 6061-T6","naranja","Apoyo local de chapa plegada")
    cambiar(m,"CH06",mamparo)
    m.pieza("Casco","NV03","Pestaña de fijación del soporte frontal",travesano,
            "Al 6061-T6","metal","Montaje al frente del casco con dos M4.")
    for i,y in enumerate((-38,38),1):
        perfil=colocar(caja((-8.75,y-4.5,14),(12,9,4.5)))
        m.pieza("Casco",f"NV05{i}","Bloque de apriete de cámara inclinada",perfil,
                "Al 6061-T6","metal","Montura lateral separada del campo óptico.")
    m.pieza("Equipos","NV06","Reserva USB-C, flexión de cable y prensaestopa",
            colocar(caja((-24.8,-9,-4),(16,18,8))),"Conjunto","grafito",
            "Alojamiento posterior removible. Verificar curva de cable comprado.",.012)
    for reserva in m.reservas:
        if reserva["id"]!="07":
            continue
        origen=(173,-51,132)
        dimensiones=(91,102,112)
        reserva.update(origen_mm=origen,dimensiones_mm=dimensiones,
                       acceso="Retirar bandeja por +X y sensores por separado",
                       contenido="EQ10 EQ11 NV01 NV06")
        m.doc.RV07.Shape=caja(origen,dimensiones)
    m.doc.recompute()


def verificar_sensores(m):
    """Rayos frontales muestreados. La prueba no mide el rendimiento óptico."""
    m.postura(CONFIG["estiba_deg"])
    formas=m.formas()

    def evaluar(origen, acimuts, elevaciones, propios, giro):
        obstaculos=[(k,f) for k,f in formas.items() if k not in propios]
        choques=[]
        for a in acimuts:
            for el in elevaciones:
                ang, alt=radians(a),radians(el)
                v=giro.multVec(V(cos(ang)*cos(alt),sin(ang)*cos(alt),sin(alt)))
                segmento=Part.makeLine(origen,origen+v*810.)
                caja_segmento=segmento.BoundBox
                for k,f in obstaculos:
                    if not caja_segmento.intersect(f.BoundBox):
                        continue
                    corte=segmento.common(f)
                    if not corte.isNull() and corte.Length>1e-5:
                        choques.append([a,el,k])
                        break
        return dict(rayos=len(acimuts)*len(elevaciones),oclusiones=choques)

    lidar = evaluar(V(LIDAR_X,0,LIDAR_Z+59),range(-45,46,5),(0,),
                    {"EQ10","NV01"},app.Rotation())
    camara = evaluar(V(CAMARA_X,0,CAMARA_Z)+app.Rotation(Y,PITCH_CAMARA).multVec(V(8.78,0,0)),
                     range(-33,34,6),range(-21,22,7),{"EQ111","EQ112"},app.Rotation(Y,PITCH_CAMARA))
    return dict(LiDAR=lidar,camara=camara,pose_deg=CONFIG["estiba_deg"],
                intervalo_lidar_grados=[-45,45],intervalo_camara_h_grados=[-33,33],
                intervalo_camara_v_grados=[-21,21],largo_rayos_m=.810)
