"""Frenos Kendrion BFK458-06N y soportes coaxiales de las dos orugas."""

from hashlib import sha256
from math import hypot, pi, sqrt

from cad.orugas6r.conjunto import ALTURA_EJE, C, GY, Part, V, X, Y, Z, anillo, app, caja, cilindro, propiedad
from cad.orugas6r.detalle_base import cambiar


ARCHIVO_FRENO = "kendrion-bfk458-06n-d10.stp"
ARCHIVO_ORIGINAL = "5028651_IPT_BFK458-06N_d10H7.stp"
URL_FRENO = "https://www.kendrion.com/en/productfinder/group/product/brakes/bfk458-06-1"
URL_CAD = ("https://www.kendrion.com/fileadmin/user_upload/Downloads/3D-Models_Step-Files/"
           "Industrial_Brakes/BFK458_einzelne_BG/INTORQ_BFK458_-_BG_06.zip")
URL_MANUAL = ("https://www.kendrion.com/fileadmin/user_upload/Downloads/"
              "Datasheets_Operating_instructions/Industrial_Brakes_INTORQ/"
              "operating-instructions-spring-applied-brake-BFK458.pdf")
SHA256_FRENO = "a9494f3be5f6e8e82c83ff2e58f23ddc84efb5fc632c00a1e62801f3d6a1ed6f"
ARCHIVO_PERNO = "damencnc-2798-m6x30.stp"
URL_PERNO = "https://www.damencnc.com/userdata/file/2798-1_M6x30_Bolt_ISO-7380-1_-_10.9_STEP214.stp"
SHA256_PERNO = "8f57b093f8ddfdc16cbe3db5f4d673a13bf7314f0b1c197c241bcd6985de1422"
FUENTES_OEM = {ARCHIVO_FRENO: URL_CAD, ARCHIVO_PERNO: URL_PERNO}
PLACAS_OEM_FRENO = tuple(f"FO{lado}{sufijo}" for lado in "ID" for sufijo in "DEH")
PERNOS_OEM_FRENO = tuple(f"FO{lado}T{i}" for lado in "ID" for i in range(1,5))
PLANO_MONTAJE_MM = 57.5
GIRO_EN_PLANO_DEG = -105.
MASA_NOMINAL_KG = .75
FUENTE_ANILLO = "https://www.americanring.com/products/snap-ring.aspx?item=DIN471-010&units=metric"


def instalar_frenos_oruga_r06(m, carpeta_proveedor):
    ruta = carpeta_proveedor / ARCHIVO_FRENO
    if sha256(ruta.read_bytes()).hexdigest() != SHA256_FRENO:
        raise ValueError(f"El CAD del freno no coincide con {ARCHIVO_ORIGINAL} del fabricante.")
    cad = Part.read(str(ruta))
    if len(cad.Solids) != 3:
        raise ValueError("Se esperaban los tres sólidos del CAD de Kendrion.")
    ruta_perno=carpeta_proveedor / ARCHIVO_PERNO
    if sha256(ruta_perno.read_bytes()).hexdigest() != SHA256_PERNO:
        raise ValueError("El CAD del perno no coincide con el STEP AP214 de DamenCNC 2798.")
    cad_perno=Part.read(str(ruta_perno))
    if len(cad_perno.Solids)!=1:
        raise ValueError("Se esperaba un sólido en el CAD de DamenCNC 2798.")

    for lado, signo in (("I", 1), ("D", -1)):
        grupo = "Oruga" + lado
        prefijo = "FO" + lado
        direccion = signo * Y
        ot = V(-C, signo * (PLANO_MONTAJE_MM + 37.1), ALTURA_EJE)
        giro = app.Rotation(X, signo * 90).multiply(app.Rotation(Z, GIRO_EN_PLANO_DEG))
        montaje = app.Placement(ot, giro)

        def alinear(forma):
            copia = forma.copy()
            copia.Placement = montaje * copia.Placement
            return copia

        def disco(inicio, r_ext, r_int, ancho):
            return anillo((-C, signo * inicio, ALTURA_EJE), r_ext, r_int, ancho, direccion)

        def eje(inicio, radio, ancho):
            return cilindro((-C, signo * inicio, ALTURA_EJE), radio, ancho, direccion)

        def pieza(codigo, titulo, forma, material, especificacion, masa=None, color="metal"):
            return m.pieza(grupo, prefijo+codigo, titulo, forma, material, color, especificacion,
                          masa, retirable=True)

        # La superficie de reacción del disco es el plano fijo z=37.1 del STEP.
        # Los tres tornillos M4 del kit sobresalen 9 mm y entran en el contraplato.
        placa = disco(46., 44.5, 13.2, PLANO_MONTAJE_MM - 46.)
        agujeros_m4 = [(0., -36.), (-31.1769145362, 18.), (31.1769145362, 18.)]
        for x, y in agujeros_m4:
            punto = montaje.multVec(V(x, y, 47.0))
            cara = montaje.multVec(V(x, y, 39.2))
            placa = placa.cut([cilindro(tuple(punto), 2.04, 10., direccion),
                               cilindro(tuple(cara), 3.7, 2.11, direccion)])

        larguero = m.doc.getObject(f"TG06{lado}2")
        refuerzo = caja((-C-36., min(signo*28., signo*34.), ALTURA_EJE-25.5),
                        (72.,6.,51.)).cut(eje(27.9, 11.05, 6.2))
        forma_larguero=larguero.Shape.fuse(refuerzo)
        anclajes=[(-23.5, -16.), (-23.5, 16.), (23.5, -16.), (23.5, 16.)]
        for i, (dx, dz) in enumerate(anclajes, 1):
            x, z = -C + dx, ALTURA_EJE + dz
            boss = cilindro((x, signo * 24.7, z), 5.7, 3.31, direccion)
            taladro = cilindro((x, signo * 24.65, z), 3.06, 9.4, direccion)
            forma_larguero = forma_larguero.fuse(boss).cut(taladro)
            pilar = anillo((x, signo * 34., z), 5., 3.13, 12., direccion)
            pieza(f"P{i}", "Separador de acero de apoyo del contraplato", pilar,
                  "Acero", "C45, Ø10 × 12 mm, paso M6; caras rectificadas.")
            paso = cilindro((x, signo * 45.95, z), 3.50, 11.6, direccion)
            asiento = cilindro((x, signo * 54.16, z), 5.38, 3.39, direccion)
            placa = placa.cut([paso, asiento])
            perno=cad_perno.copy()
            perno.Placement=app.Placement(V(x,signo*54.18,z),app.Rotation(X,-direccion))*perno.Placement
            fijacion=pieza(f"T{i}", "DamenCNC 2798 · tornillo de cabeza baja M6 × 30", perno,
                           "Acero", "ISO 7380-1 clase 10.9, STEP original DamenCNC, cabeza Ø10,5 × 3,3 mm.")
            propiedad(fijacion,"App::PropertyString","CADProveedor",URL_PERNO)
        cambiar(m, larguero.Name, forma_larguero.removeSplitter(),
                "Larguero externo con refuerzo posterior y cuatro asientos M6 de freno")
        pieza("A", "Contraplato fijo y superficie de fricción del freno", placa, "Acero",
              "S235JR, Rz6, planitud <0,06 mm, batimiento axial ≤0,03 mm. Taladros M4 PCD 72 mm.")

        # El freno toma el par del mismo eje que las coronas. Se preservan el
        # apoyo doble de la oruga y el acople existente con el motorreductor.
        objeto_eje = m.doc.getObject(f"TG02{lado}")
        extension = eje(47., 5., 32.1).cut(disco(76.58, 5.1, 4.80, 1.10))
        # Chaveta DIN 6885 del cubo OEM Ø10 H7. En sus coordenadas originales
        # el chavetero está a -Y y mide 3 mm de ancho.
        ranura = alinear(caja((-1.515, -6.45, 18.05), (3.03, 3.11, 18.10)))
        objeto_eje = cambiar(m, objeto_eje.Name, objeto_eje.Shape.fuse(extension).cut(ranura).removeSplitter(),
                             "Eje de tracción escalonado con salida Ø10 para cubo de freno")
        objeto_eje.Proceso = "42CrMo4+QT. Ajuste del cubo Ø10 H7 y chaveta DIN 6885. Ranura DIN 471 de Ø9,6 × 1,10."
        cambiar(m, f"TR{lado}09", disco(47., 12., 5.03, 1.),
                "Anillo terminal de retención con paso Ø10")
        chaveta = alinear(caja((-1.48, -6.34, 18.35), (2.96, 2.98, 17.5)))
        pieza("C", "Chaveta comercial 3 × 3 × 18 del cubo", chaveta, "Acero",
              "DIN 6885 A, ancho nominal 3 mm, fijación axial separada.")
        # Anillo partido de resorte según la envolvente de DIN471-010.
        ranura_y = signo*76.62
        tope = disco(76.62, 6.72, 4.81, .99)
        centro_tope=V(-C, ranura_y, ALTURA_EJE)
        for dz in (-1.69, 1.69):
            extremo = centro_tope + V(6.5, 0, dz)
            tope = tope.fuse(cilindro(tuple(extremo), 1.55, .99, direccion))
            tope = tope.cut(cilindro(tuple(extremo-.02*direccion), .76, 1.03, direccion))
        abertura = caja((-C+3., min(ranura_y, ranura_y+signo*.99)-.02, ALTURA_EJE-.36), (7., 1.03, .72))
        anillo_retencion = pieza("R", "American Ring DIN471-010 para eje Ø10", tope.cut(abertura), "Acero",
                                 "Acero de resorte, geometría de integración a partir de ficha comercial.")
        propiedad(anillo_retencion, "App::PropertyString", "FichaProveedor", FUENTE_ANILLO)

        componentes = (
            ("D", "Rotor y placa de armadura", 0, .145),
            ("E", "Estator, tornillería suministrada y cable", 1, .555),
            ("H", "Cubo de freno Ø10 H7", 2, .050),
        )
        for cod, titulo, indice, masa in componentes:
            obj = pieza(cod, "Kendrion BFK458-06N · " + titulo, alinear(cad.Solids[indice]),
                        "Conjunto", "STEP original Kendrion, 24 V DC, módulo normal, talla 06.",
                        masa, color="grafito" if cod=="E" else "acero")
            propiedad(obj, "App::PropertyString", "CADProveedor", URL_CAD)
            propiedad(obj, "App::PropertyString", "ArchivoProveedor", ARCHIVO_ORIGINAL)

    m.doc.recompute()


def datos_frenos_oruga_r06(m):
    """Ficha de los frenos y cotas conservadoras para el modelo físico."""
    formas = m.formas(lambda fila: fila.objeto.Name.startswith(("FOI", "FOD")))
    verificacion = {}
    for lado in "ID":
        piezas = {codigo: forma for codigo, forma in formas.items() if codigo.startswith(f"FO{lado}")}
        puntos = [p for s in piezas.values() for p in s.tessellate(.15)[0]]
        verificacion[lado] = dict(
            piezas_desmontables=sorted(piezas),
            centro_eje_mm=[-C, GY if lado=="I" else -GY, ALTURA_EJE],
            radio_horizontal_muestreado_mm=max(hypot(p.x, p.y) for p in puntos),
            altura_minima_mm=min(p.z for p in puntos),
            anchura_exterior_desde_centro_mm=max(abs(p.y) for p in puntos),
        )
    par_comprobacion=8.
    # Tensiones de primer orden bajo dos veces el par nominal del freno.
    radio_soporte=hypot(23.5,16.)/1000
    reaccion_m6=par_comprobacion/(4*radio_soporte)
    reaccion_m4=par_comprobacion/(3*.036)
    fuerza_chaveta=2*par_comprobacion/.010
    cortante_eje_MPa=1.8*16*par_comprobacion/(pi*.010**3)/1e6
    fluencia=750.
    resistencias=dict(
        par_comprobacion_Nm=par_comprobacion, eje_fluencia_adoptada_MPa=fluencia,
        eje_kt_estimado=1.8, eje_equivalente_por_torsion_MPa=sqrt(3)*cortante_eje_MPa,
        eje_factor_fluencia=fluencia/(sqrt(3)*cortante_eje_MPa),
        fuerza_tangencial_por_M6_N=reaccion_m6, fuerza_tangencial_por_M4_N=reaccion_m4,
        cortante_chaveta_MPa=fuerza_chaveta/(3.*17.), apoyo_chaveta_MPa=fuerza_chaveta/(1.5*17.),
        alcance="Cálculo simplificado de torsión y cortante. Verificar fatiga, apoyo, precarga y rosca de aluminio en ensayo.",
    )
    return dict(
        fabricante="Kendrion INTORQ", referencia="BFK458-06N, servicio 4 N·m, 24 V DC, cubo Ø10 H7",
        principio="Aplicado por muelle y liberado eléctricamente. Montaje directo a la salida de oruga, 1:1.",
        ficha=URL_FRENO, manual=URL_MANUAL, fuente_cad=URL_CAD, archivo_cad=ARCHIVO_FRENO,
        archivo_original=ARCHIVO_ORIGINAL, sha256=SHA256_FRENO,
        masa_nominal_por_freno_kg=MASA_NOMINAL_KG, potencia_nominal_W=20., voltaje_V=24.,
        energia_maxima_por_frenada_J=3000., par_dinamico_nominal_Nm=4.,
        velocidad_referencia_catalogo_rpm=100., inercia_adicional_eje_kg_m2=.00015,
        par_dinamico_Nm=3.2, par_estatico_Nm=3.2, criterio_par="80% del par de catálogo; sin crédito por mayor fricción estática.",
        retardo_nom_s=.050, rampa_nom_s=.040, retardo_adverso_s=.100, rampa_adversa_s=.060,
        retardo_tabla_10_205_V_s=.015, rampa_tabla_10_205_V_s=.013,
        criterio_tiempo="Retardos de cálculo para 24 V DC a cualificar. El fabricante publica referencia para 205 V.",
        plano_montaje_local_mm=PLANO_MONTAJE_MM, giro_plano_deg=GIRO_EN_PLANO_DEG,
        geometria_por_lado=verificacion, soporte=resistencias,
        fijacion_pernos=dict(modelo="DamenCNC 2798 M6 × 30 clase 10.9",archivo=ARCHIVO_PERNO,
                             proveedor=URL_PERNO,sha256=SHA256_PERNO),
    )


def verificar_servicio_frenos_r06(m):
    """Barrido discreto de extracción axial de los módulos y fijaciones."""
    from verificar import interferencias

    originales=m.formas()
    resultados={}
    for lado,signo in (("I",1),("D",-1)):
        prefijo="FO"+lado
        piezas=originales.copy()
        etapas=[("cuerpo comercial", ("D","E")),
                ("cubo tras liberar anillo DIN 471", ("H",)),
                ("pernos M6 desde el exterior", ("T1","T2","T3","T4")),
                ("contraplato y separadores", ("A","P1","P2","P3","P4"))]
        registros=[]
        for nombre,sufijos in etapas:
            codigos=[prefijo+c for c in sufijos]
            if sufijos==("H",):
                # Apertura elástica con alicate DIN 5254, fuera del barrido axial.
                piezas.pop(prefijo+"R")
            estaticas=[k for k in piezas if k not in codigos]
            pares=[(a,b) for a in codigos for b in estaticas]
            cruces=[]
            muestras=(0.7,4.,12.,24.,48.,95.)
            for avance in muestras:
                desplazadas={}
                for codigo in codigos:
                    forma=piezas[codigo].copy()
                    forma.translate((signo*avance)*Y)
                    desplazadas[codigo]=forma
                choques=interferencias(piezas|desplazadas,pares)
                if choques:
                    cruces.append(dict(avance_mm=avance,interferencias=choques))
            registros.append(dict(etapa=nombre,muestras_mm=muestras,cruces=cruces))
            for codigo in codigos:
                piezas.pop(codigo)
        resultados[lado]=registros
    return resultados
