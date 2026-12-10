"""Asiento axial y retención positiva reforzada del efector AETHER R07."""

from math import hypot, pi, sqrt

from cad.fase7.ensamblaje import Part, V, X, Y, anillo, app, caja, cilindro, propiedad
from cad.orugas6r.detalle_base import cambiar
from cad.orugas6r.detalle_pinza import X_HUSILLO, Z_GUIAS
from cad.orugas6r.frenos_oruga_r06 import ARCHIVO_PERNO as M6_STEP, URL_PERNO as M6_URL
from cad.orugas6r.geometria import CONFIG
from cad.orugas6r.valores_pinza_r04 import MASA_CARGA_KG

FUENTES_OEM = {M6_STEP: M6_URL}
FUENTE_GUIA = "https://uk.misumi-ec.com/files/images/products/docs/linearshafts.pdf#page=7"
FUENTE_ALUMINIO = "https://online.kaiseraluminum.com/depot/PublicProductInformation/Document/1010/Kaiser_Aluminum_Sheet___Plate.pdf#page=21"
FUENTE_174 = "https://www.carpentertechnology.com/hubfs/7407324/Material%20Saftey%20Data%20Sheets/Custom%20630%20%2817-4%20PH%29.pdf#page=6"
FUENTE_316L = "https://www.outokumpu.com/en/products/product-ranges/-/media/files/products/supra/outokumpu-supra-range-datasheet.pdf#page=7"
FUENTE_MECANICA = "https://engineeringlibrary.org/reference/simple-beam-bending-air-force-stress-manual"
FUENTE_TORNILLOS = "https://ntrs.nasa.gov/citations/19900009424"
FUENTE_BRONCE = "https://www.ampcometal.com/documents/Technical-Datasheet-AMPCO-18-EN.pdf#page=2"
AL = "Al 7075-T651"
INOX = "Acero inoxidable 17-4PH H1150"
DENSIDAD_AL = 2.81e-6
DENSIDAD_INOX = 7.80e-6
DEN_316 = 8.0e-6


def parametros():
    return {
        "asiento_y_mm": 29., "asiento_z_mm": 31., "holgura_asiento_mm": .20,
        "radio_asiento_mm": 7.5, "radio_paso_cabeza_mm": 5.4, "radio_piloto_mm": 3.12,
        "guia_d_mm": 10., "guia_l_mm": 172., "guia_limite_adoptado_MPa": 650.,
        "guia_x_mm": 48.5, "guia_z_mm": 15.5, "apoyo_guia_interior_mm": 47.,
        "llave_x_mm": 22., "llave_z_mm": 19., "llave_salida_mm": 4.,
        "rigidez_asiento_ensayo_N_m": 1.0e6, "amortiguamiento_asiento_ensayo_N_s_m": 110.,
        **CONFIG.get("pinza_r07", {}),
    }


def referencia(objeto, enlace, *, original=True):
    propiedad(objeto, "App::PropertyString", "CADProveedor" if original else "FichaProveedor", enlace)


def cambiar_material(m, codigo, forma, nombre, proceso, material, densidad):
    objeto=cambiar(m,codigo,forma,nombre,forma.Volume*densidad)
    objeto.MaterialNominal=material
    objeto.Proceso=proceso
    return objeto


def retirar(modelo, codigos):
    modelo.items[:]=[fila for fila in modelo.items if fila.objeto.Name not in codigos]
    for codigo in codigos:
        modelo.doc.removeObject(codigo)


def resaltes_asiento(m, proveedor, p):
    tcp=CONFIG["geometria_mm"]["eje6_a_tcp"]
    tapa_x=tcp-30.
    frente=tapa_x-p["holgura_asiento_mm"]
    radio=p["radio_asiento_mm"]
    paso=p["radio_paso_cabeza_mm"]
    cuerpo_cad=Part.read(str(proveedor/M6_STEP))
    taladros=[]
    costillas=[]
    chapa=m.doc.PI01.Shape
    # Placa posterior de reacción integrada en la brida. Se conservan
    # el piloto del reductor y el acceso axial a sus tres tornillos.
    placa=anillo((7.9,0,0),31.,16.5,4.7,X)
    for yi in (-1,1):
        for zi in (-1,1):
            lado=f"{'D' if yi<0 else 'I'}{'A' if zi<0 else 'B'}"
            y=yi*p["asiento_y_mm"]
            z=zi*p["asiento_z_mm"]
            # Diagonal de 14 mm desde la brida hasta el tubo de compresión.
            # El perfil bajo mantiene libres la correa y su guardia sobre Y=0.
            origen=V(9.,yi*17,zi*16)
            fondo=V(26.,y,z)
            giro=app.Rotation(X,fondo-origen)
            nervio=caja((0,-6.7,-6.1),((fondo-origen).Length+1.,13.4,12.2))
            nervio.Placement=app.Placement(origen,giro)
            tubo=cilindro((24.5,y,z),radio+1.3,frente-3.6-24.5,X)
            y_guia=yi*p['apoyo_guia_interior_mm']
            z_guia=zi*p['guia_z_mm']
            refuerzo=caja((41.,min(y,y_guia)-3.5,min(z_guia,z)-4.5),
                          (13.,abs(y_guia-y)+7.0,abs(z-z_guia)+9.0))
            # Los apoyos intermedios reciben ambos sentidos de flexión de la guía.
            taladros.append(cilindro((p['guia_x_mm'],min(y,y_guia)-3.51,z_guia),
                                     p['guia_d_mm']/2+.075,abs(y_guia-y)+7.02,Y))
            costillas.extend((nervio,tubo,refuerzo))
            tornillo=cuerpo_cad.copy()
            tornillo.Placement=app.Placement(V(frente-3.46,y,z),app.Rotation(X,-X))*tornillo.Placement
            torn=m.pieza("Brida",f"R7T{lado}","DamenCNC 2798 M6 × 30 de retención del asiento",
                         tornillo,"Acero","metal","ISO 7380-1 clase 10.9. Original STEP sin modificar.",
                         familia="R7-ASIENTO-M6",retirable=True)
            referencia(torn,M6_URL)
            # El aro plano descarga sobre la cara del tubo. El tornillo y su
            # cabeza quedan 0,16 mm detrás de la superficie portante.
            apoyo=anillo((frente-3.6,y,z),radio,paso,3.6,X)
            m.pieza("Brida",f"R7A{lado}","Aro plano de asiento axial del portacarga",
                    apoyo,INOX,"arena","Rectificar cara portante y ajustar coplanaridad ≤0,05 mm. Ø15/10,8 × 3,6.",
                    apoyo.Volume*DENSIDAD_INOX,familia="R7-ASIENTO-INOX")
            taladros.extend([
                cilindro((frente-33.8,y,z),p["radio_piloto_mm"],30.3,X),
                cilindro((frente-3.9,y,z),3.6,.56,X),
            ])
    soporte=chapa.fuse([placa,*costillas]).cut(taladros).removeSplitter()
    motor=m.doc.PI03.Shape.BoundBox
    holgura_motor=cilindro(((motor.XMin+motor.XMax)/2,motor.YMin-.15,0),
                           motor.ZLength/2+.18,54.17,Y)
    fijos=("PI12","PI02T1","PI02T2","PS03","PS041","PS042")
    soporte=soporte.cut([holgura_motor,*[m.doc.getObject(k).Shape for k in fijos]]).removeSplitter()
    travesano=m.doc.PI09
    travesano.Shape=travesano.Shape.cut(soporte).removeSplitter()
    travesano.Proceso="Liberar los dos pasos de los apoyos intermedios de las guías. Mantener las fijaciones de ambos cartuchos."
    cambiar_material(m,"PI01",soporte,"Brida 7075-T651 con marco de reacción de cuatro puntos",
        "Fabricar marco de una pieza. Controlar piloto Ø15,1, asentamiento y tornillos del reductor. "
        "Cuatro tubos con rosca ciega M6 × 1.",AL,DENSIDAD_AL)


def reforzar_guias(m,p):
    d,l=p["guia_d_mm"],p["guia_l_mm"]
    radio=d/2
    x=p['guia_x_mm']
    cotas_z=(-p['guia_z_mm'],p['guia_z_mm'])
    codigo_guia=f"SSFJW{d:g}-{l:g}-M3-N3"
    for i,z in enumerate(cotas_z,1):
        guia=cilindro((x,-l/2,z),radio,l,Y)
        for s in (-1,1):
            guia=guia.cut(cilindro((x,s*(l/2+.02),z),1.21,6.05,-s*Y))
            reten=m.doc.getObject(f'PI24{i}{1 if s<0 else 2}')
            reten.Shape=reten.Shape.translated(V(x-X_HUSILLO,s*(l/2-86.),z-Z_GUIAS[i-1]))
        objeto=cambiar_material(m,f"PI05{i}",guia,f"MISUMI {codigo_guia} · guía bilateral Ø{d:g} g6",
            "Acero inoxidable 440C o equivalente del catálogo. M3 en ambos extremos; CAD por cotas publicadas.",
            "Acero inoxidable 440C",7.70e-6)
        referencia(objeto,FUENTE_GUIA,original=False)
    travesano=m.doc.PI09
    for i,extremo in enumerate((-86.,79.),1):
        cartucho=m.doc.getObject(f"PI04{i}")
        soportes=[cilindro((x,extremo,z),radio+1.40,7.,Y) for z in cotas_z]
        taladros=[cilindro((x,extremo-.05,z),radio+.05,7.10,Y) for z in cotas_z]
        taladros.extend(cilindro((xc,extremo+3.5,13.45),1.53,8.70,app.Vector(0,0,1))
                        for xc in (42.,55.))
        forma=cartucho.Shape.fuse(soportes).cut(taladros).removeSplitter()
        cambiar_material(m,cartucho.Name,forma,"Cartucho con dos apoyos de guía reforzados",
            f"Escariar los dos apoyos Ø{d:g} H7. Conservar la cajera del rodamiento del husillo.",AL,DENSIDAD_AL)
        travesano.Shape=travesano.Shape.cut(soportes).removeSplitter()
        carro=m.doc.getObject(f"PI06{i}")
        soportes_movil=[cilindro((x,-8,z),radio+2.45,16.,Y) for z in cotas_z]
        carro.Shape=carro.Shape.fuse(soportes_movil).cut([
            cilindro((x,-8.01,z),radio+1.23,16.02,Y) for z in cotas_z]).removeSplitter()
        for j,z in enumerate(cotas_z,1):
            casquillo=anillo((x,-8,z),radio+1.19,radio+.035,16.,Y)
            cambiar_material(m,f"PI21{i}{j}",casquillo,f"Casquillo de bronce Ø{d:g}/{d+2.4:g} × 16",
                "Tornear de barra extruida y comprobar Rₚ ≥270 MPa y juego diametral a la recepción.",
                "Bronce de aluminio AMPCO 18 extruido",7.45e-6)
    for codigo,radio_paso in (("PI12",radio+.1),("PI19",radio+.1),("PI09",radio+.10),("PS03",radio+.10)):
        objeto=m.doc.getObject(codigo)
        objeto.Shape=objeto.Shape.cut([cilindro((x,-86.2,z),radio_paso,172.4,Y)
                                      for z in cotas_z]).removeSplitter()
    pasos_carros=[cilindro((x,y,z),radio+2.54,21.2,Y) for y in (-73.1,51.9) for z in cotas_z]
    travesano.Shape=travesano.Shape.cut(pasos_carros).removeSplitter()


def reforzar_mordazas(m, p):
    tcp=CONFIG["geometria_mm"]["eje6_a_tcp"]
    lx,lz,prof=(p["llave_x_mm"],p["llave_z_mm"],p["llave_salida_mm"])
    retirar(m,[f"PI23{i}{j}" for i in (1,2) for j in (1,2)])
    retirar(m,[f"PI22{i}{j}" for i in (1,2) for j in (1,2)])
    for i,s in enumerate((-1,1),1):
        carro=m.doc.getObject(f"PI06{i}")
        dedo_viejo=m.doc.getObject(f"PI07{i}")
        pad=m.doc.getObject(f"PI08{i}")
        # Corredera y dedo mecanizados de un bloque. La transición integral
        # pasa la flexión y el par sin exponer dos tornillos a la apertura.
        pie=caja((52.1,8.01 if s>0 else -12.2,-17.7),(11.1,4.19,35.4))
        viga=caja((60.,0 if s>0 else -10.4,-11.8),(tcp+22.-60.,10.4,23.6))
        lengua=caja((tcp-lx/2,-prof if s>0 else -.05,-lz/2),(lx,prof+.05,lz))
        cantos=[e for e in lengua.Edges if abs(e.CenterOfMass.y+prof*s)<1e-7]
        lengua=lengua.makeChamfer(.55,cantos)
        union=caja((54.75,-8.4,-17.65),(5.05,16.8,35.3))
        mordaza=pie.fuse([viga,lengua,union,carro.Shape]).removeSplitter()
        # Se repone el material de los dos antiguos agujeros de la unión.
        mordaza=mordaza.fuse([cilindro((55.,-7.99,z),1.51,15.98,Y) for z in (-7.5,7.5)])
        mordaza=mordaza.cut([cilindro((p['guia_x_mm'],-13.,z),p['guia_d_mm']/2+.12,26.,Y)
                            for z in (-p['guia_z_mm'],p['guia_z_mm'])]).removeSplitter()
        cambiar_material(m,dedo_viejo.Name,mordaza,"Dedo y corredera integrales de 17-4PH con llave positiva",
            "Fresar de bloque. Escariar asientos de bronce, controlar transición, rectificar lengua "
            f"{lx:g} × {lz:g} de salida nominal {prof:g} mm.",
            INOX,DENSIDAD_INOX)
        retirar(m,[pad.Name,carro.Name])
    caja_carga=m.doc.Pieza.Shape
    lx_c=lx + .8
    lz_c=lz + .7
    for s in (-1,1):
        y=48.8 if s>0 else -60.
        apoyo=caja((-16.,y,-14.),(32.,11.2,28.))
        caja_carga=caja_carga.fuse(apoyo).cut(caja((-lx_c/2,54.5 if s>0 else -60.05,-lz_c/2),
                                                       (lx_c,5.55,lz_c)))
    cambiar_material(m,"Pieza",caja_carga.removeSplitter(),"Carcasa 17-4PH con alojamientos de las llaves R07",
        f"Mecanizar cajeras de {lx_c:g} × {lz_c:g} y paso de llave 5,5 mm. Recalcular lastre tras fabricación.",
        INOX,DENSIDAD_INOX)


def respaldar_tapa(m,p):
    tapa=m.doc.PC01.Shape
    # Dos vigas interiores de respaldo por detrás de las dos filas de apoyo.
    # Transfieren la compresión a los dos hombros laterales de la carcasa.
    for s in (-1,1):
        a=p["asiento_z_mm"]
        z=s*a - 8.
        puente=caja((-28.05,-57.95,z),(6.05,115.9,16.))
        # Libera las cuatro torres roscadas existentes del portacarga.
        for y in (-44.,44.):
            puente=puente.cut(cilindro((-28.1,y,s*35.),3.65,6.2,X))
        # Los espacios de apoyo del lastre conservan sus tolerancias.
        puente=puente.cut(m.doc.Pieza.Shape)
        tapa=tapa.fuse(puente).removeSplitter()
    cambiar_material(m,"PC01",tapa,"Tapa 316L con dos vigas integrales de reparto axial",
        "Rectificar la cara hacia el asiento. Vigas de 16 mm y respaldo de 6 mm en dos filas.",
        "Acero inoxidable 316L",DEN_316)


def ajustar_lastre(m):
    partes=[fila for fila in m.items if fila.grupo=="Carga" and fila.objeto.Name not in ("PC03","PC041","PC042")]
    masa_base=sum(fila.masa_nominal for fila in partes)
    ancho,alto=62.,44.
    area=ancho*alto
    area_apoyo=pi*6.**2
    largo=((MASA_CARGA_KG-masa_base)/DEN_316-56*area_apoyo)/(area-area_apoyo)
    if not 0<largo<55.5:
        raise ValueError("El lastre resultante no entra en su alojamiento.")
    geometria=caja((-largo/2,-ancho/2,-20.),(largo,ancho,alto))
    cambiar(m,"PC03",geometria,masa=geometria.Volume*DEN_316)
    for i,inicio in enumerate((-28.,largo/2),1):
        ajuste=cilindro((inicio,0,0),6.,28-largo/2,X)
        cambiar(m,f"PC04{i}",ajuste,masa=ajuste.Volume*DEN_316)


def instalar_pinza_r07(m,proveedor):
    p=parametros()
    reforzar_guias(m,p)
    reforzar_mordazas(m,p)
    resaltes_asiento(m,proveedor,p)
    respaldar_tapa(m,p)
    ajustar_lastre(m)
    m.doc.recompute()


def interfaz_pinza_r07(masas):
    """Capacidades por ruta y magnitudes del contacto en el marco del TCP."""
    p=parametros()
    masa=masas['Carga']['masa']
    d=p['guia_d_mm']
    apoyo_interior=p['apoyo_guia_interior_mm']
    apoyo_exterior=p['guia_l_mm']/2-3.5
    luz=apoyo_exterior-apoyo_interior
    a,b=luz/2,luz/2
    inercia=pi*d**4/64
    z_circ=inercia/(d/2)
    e_guia=200000.
    k_guia=3*e_guia*inercia*luz/(a**2*b**2)
    sigma_guia=luz/(4*z_circ)

    largo_viga=55.
    base_dedo=23.6
    paso_dedo=10.4
    i_dedo=base_dedo*paso_dedo**3/12
    z_dedo=i_dedo/(paso_dedo/2)
    k_dedo=3*197000*i_dedo/largo_viga**3
    k_marco=8500.
    rigidez=1000/(1/k_guia+1/k_dedo+1/k_marco)
    coef_amortiguamiento=.11
    c=2*coef_amortiguamiento*sqrt(rigidez*masa)
    palanca=p['llave_z_mm']/1000
    k_rot=[rigidez*e**2 for e in (.060,palanca,.060)]

    contacto_diente=p['llave_x_mm']*p['llave_z_mm']
    z_diente=p['llave_x_mm']*p['llave_z_mm']**2/6
    # La equivalencia escalar se conserva para comparar con R06. La decisión
    # de retención se toma por sección, apoyo y contacto direccional.
    propiedades={
        'flexion_guia_440C':(sigma_guia,p['guia_limite_adoptado_MPa']),
        'flexion_mordaza_17_4PH':(1.65*largo_viga/z_dedo,725.),
        'flexion_llave_integral':(1.65*hypot(p['llave_salida_mm']/z_diente,sqrt(3)/contacto_diente),725.),
        'aplastamiento_alojamiento_17_4PH':(1.3/(p['llave_z_mm']*2.5),725.),
    }
    modo=min(propiedades,key=lambda k: propiedades[k][1]/propiedades[k][0])
    fluencia=min(limite/coeficiente for coeficiente,limite in propiedades.values())
    datos={
        'masa_carga_kg':masa,
        'fuerza_admisible_N':fluencia/3,
        'umbral_fluencia_o_engrane_N':fluencia,
        'pieza_limitante_fluencia_en_umbral':modo,
        'codigos_CAD_guias':['PI051','PI052'],
        'guia_fluencia_MPa':p['guia_limite_adoptado_MPa'],
        'guia_flexion_MPa_por_N':sigma_guia,
        'rigidez_translacion_N_m':rigidez,
        'amortiguamiento_translacion_N_s_m':c,
        'rigidez_giro_Nm_rad':k_rot,
        'amortiguamiento_giro_Nms_rad':[2*coef_amortiguamiento*sqrt(k*masas['Carga']['inercia'][i][i])
                                       for i,k in enumerate(k_rot)],
        'brazo_par_minimo_m':palanca,
        'solape_minimo_exigido_mm':2.8,
        'solape_inicial_mm':p['llave_salida_mm']-.55-.35,
        'espesor_diente_x_mm':p['llave_x_mm'],
        'espesor_diente_z_mm':p['llave_z_mm'],
        'tensiones_por_unidad_de_fuerza':{
            k:{'MPa_por_N':coeficiente,'fluencia_MPa':limite,'fuerza_fluencia_N':limite/coeficiente}
            for k,(coeficiente,limite) in propiedades.items()
        },
        'luz_guia_mm':luz,'inercia_guia_mm4':inercia,'E_guia_MPa':e_guia,
        'rigidez_guia_N_mm':k_guia,'rigidez_mordaza_N_mm':k_dedo,'rigidez_marco_asumida_N_mm':k_marco,
        'fuentes':{'guia':FUENTE_GUIA,'placa_7075':FUENTE_ALUMINIO,'acero_17_4PH':FUENTE_174,
                   'acero_316L':FUENTE_316L,'bronce':FUENTE_BRONCE,'flexion':FUENTE_MECANICA,'pernos':FUENTE_TORNILLOS,
                   'norma_pernos':'https://www.iso.org/standard/60610.html'},
    }
    datos['verificacion_direccional']={
        'factor_fluencia':3.,
        'marco':'TCP, ejes XYZ de la pinza. Se verifica cada lado con toda la resultante aplicada.',
        'semiluz_mordaza_mm':60.,
        'x_guia_relativo_tcp_mm':p['guia_x_mm']-CONFIG['geometria_mm']['eje6_a_tcp'],
        'z_guia_mm':p['guia_z_mm'],
        'guia_d_mm':d,
        'apoyo_guia_interior_mm':apoyo_interior,
        'apoyo_guia_exterior_mm':apoyo_exterior,
        'ancho_apoyo_guia_mm':7.,
        'fluencia_apoyo_guia_MPa':435.,
        'ancho_casquillo_mm':16.,
        'brazo_carga_casquillo_mm':12.,
        'fluencia_casquillo_MPa':270.,
        'x_raiz_mordaza_mm':60.-CONFIG['geometria_mm']['eje6_a_tcp'],
        'ancho_raiz_mordaza_y_mm':paso_dedo,
        'alto_raiz_mordaza_z_mm':base_dedo,
        'fluencia_mordaza_MPa':725.,
        'factor_entalla_mordaza':1.65,
        'factor_modulo_torsion_mordaza':.2,
        'largo_llave_mm':p['llave_x_mm'],
        'alto_llave_mm':p['llave_z_mm'],
        'profundidad_apoyo_llave_mm':2.5,
        'reserva_desgaste_mm':.10,
        'fluencia_cajera_MPa':725.,
        'validez_cajera':('Ambas llaves tienen solape. El momento de cabeceo My y las fuerzas se ' 
                          'atribuyen por entero a una llave. Mx y Mz se transmiten con un par de ' 
                          'reacciones opuestas entre llaves; requiere mantener los dos encastres.'),
    }
    y,z=p['asiento_y_mm']/1000,p['asiento_z_mm']/1000
    area_anillo=pi*(p['radio_asiento_mm']**2-p['radio_paso_cabeza_mm']**2)
    ancho,espesor,voladizo_tapa=16.,8.,6.
    z_respaldo=ancho*espesor**2/6
    sigma_respaldo=1.5*voladizo_tapa/z_respaldo
    sigma_nervio=1.5*(1/(13.4*12.2)+hypot(12.,15.)/(13.4*12.2**2/6))
    capacidades=[170/sigma_respaldo,435/sigma_nervio,725*area_anillo]
    fuerza_punto=min(capacidades)
    datos['asiento']={
        'centro_plano_m':[-(30+p['holgura_asiento_mm'])/1000,0.,0.],
        'semilados_z_y_m':[.040,.040],
        'puntos_carga_m':[[-.030,s*y,t*z] for s in (-1,1) for t in (-1,1)],
        'rigidez_por_punto_N_m':p['rigidez_asiento_ensayo_N_m'],
        'amortiguamiento_por_punto_N_s_m':p['amortiguamiento_asiento_ensayo_N_s_m'],
        'fuerza_admisible_N':2*fuerza_punto/3,
        'fuerza_admisible_por_punto_N':fuerza_punto/3,
        'umbral_fluencia_N':2*fuerza_punto,
        'carrera_elastica_max_m':.001,
        'area_anillo_mm2':area_anillo,
        'modulo_respaldo_mm3':z_respaldo,
        'sigma_respaldo_MPa_por_N':sigma_respaldo,
        'sigma_nervio_MPa_por_N':sigma_nervio,
        'asiento_alcance':'Flexión nominal del nervio y del respaldo y compresión del aro. El par en la brida AK40 se comprueba por separado.',
    }
    return datos
