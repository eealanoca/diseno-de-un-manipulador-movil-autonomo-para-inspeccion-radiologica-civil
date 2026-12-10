"""Estabilizadores delanteros abatibles con bloqueo de posición."""

from math import hypot

from cad.fase7.ensamblaje import V, X, Y, Z, anillo, app, caja, cilindro
from cad.orugas6r.conjunto import pieza_cuadrada_hueca

X_EJE, Z_EJE, Y_EJE = 190., 76., 116.
LARGO = 144.
CONFIGURACION = {
    "apoyo_x_trasero_m":.140, "apoyo_x_delantero_conservador_m":.314,
    "apoyo_y_conservador_m":.110, "carga_compresion_por_apoyo_N":550.,
    "factor_fluencia_exigido":3.,
}


def instalar_estabilizadores(m):
    m.celda(13,"ApoyosDesplegados","0","0 = estiba, 1 = apoyos delanteros abajo y bloqueados.")
    m.celda(14,"PasadorApoyoInsertado","0","Insertar solo con ApoyosDesplegados = 1 y ambas zapatas apoyadas.")
    mamparo=m.doc.CH06.Shape
    for lado,s in (("I",1),("D",-1)):
        y=s*Y_EJE
        cod="ET"+lado
        grupo="Apoyo"+lado
        m.grupo(grupo,"Estabilizador abatible "+lado,"Base")
        m.grupos[grupo].setExpression(
            "Placement",f"placement(vector({X_EJE:g} mm; {y:g} mm; {Z_EJE:g} mm); rotation(vector(0;1;0); (270 + 90 * Parametros.ApoyosDesplegados) * 1 deg))")
        fijar=lambda id_,nombre,forma,material="Acero",proceso="Mecanizado":m.pieza(
            "Casco",cod+id_,nombre,forma,material,"metal",proceso,retirable=True)
        movil=lambda id_,nombre,forma,material="Al 6061-T6",proceso="Mecanizado":m.pieza(
            grupo,cod+id_,nombre,forma,material,"naranja",proceso,retirable=True)
        placa=caja((174,y-13,54),(12,26,46))
        placa=placa.cut(caja((179,y-7.2,53.95),(7.1,14.4,46.10)))
        for i,z in enumerate((58,96),1):
            taladro=cilindro((170,y,z),3.3,16,X)
            mamparo=mamparo.cut(taladro)
            placa=placa.cut(taladro).cut(cilindro((176.01,y,z),5.,10.1,X))
            fijar(f"S{i}","Perno M6 de anclaje de apoyo",
                  cilindro((170,y,z),2.94,6.02,X).fuse(cilindro((176.02,y,z),4.85,2.8,X)),
                  proceso="Clase 8.8, refuerzo posterior del mamparo a comprobar.")
        orejas=[]
        for yi in (y-12,y+8):
            brazo_fijo=caja((179,yi,68),(X_EJE+27-179,4,16))
            orejas.append(brazo_fijo)
        soporte=placa.fuse(orejas).cut(
            [cilindro((x,y-12.01,Z_EJE),4.15,24.02,Y) for x in (X_EJE,X_EJE+22)])
        fijar("B","Camisa fija y alas de la horquilla",soporte.removeSplitter(),
              "Acero","Placa soldada con dos alas; asiento de eje Ø8.")
        fijar("E","Pasador fijo Ø8 de bisagra",cilindro((X_EJE,y-12,Z_EJE),4,24,Y),
              proceso="Eje con retención axial en ambos extremos.")
        tubo=pieza_cuadrada_hueca((8,-7,-8),(LARGO-8,14,16),2,0)
        ojo=anillo((0,-7,0),10,4.15,14,Y)
        brazo=tubo.fuse(ojo).cut(cilindro((22,-7.05,0),4.18,14.10,Y)).removeSplitter()
        movil("C","Brazo plegable de estabilización",brazo,"Acero",
              "42CrMo4+QT, perfil 14 × 16 × 2 mm y buje integrado.")
        # Horquilla atornillada para bajar el pie de nivelación. Plantilla
        # geométrica de la unidad de husillo con tope axial.
        collar=anillo((LARGO-8,0,-63),10,6.05,54,Z)
        movil("T","Guía de husillo de nivelación y pie",
              collar,"Acero","Casquillo ajustable; verificar arrastre y bloqueo axial.")
        movil("P","Husillo y zapata antideslizante",
              cilindro((LARGO-8,0,-71),5.85,62,Z).fuse(
                  cilindro((LARGO-8,0,-Z_EJE),15,5,Z)).removeSplitter(),
              "Acero","Rosca trapezoidal nominal y articulación de zapata por detallar.")
        # Tope a compresión desplegado. Dos pulsadores deben confirmar
        # posición y contacto antes de liberar las juntas del brazo.
        pasador=fijar("F","Pasador Ø8 de bloqueo de posición desplegada",
               cilindro((X_EJE+22,y-12,Z_EJE),4,24,Y),
               proceso="Inserción tras desplegar. Confirmar posición y contacto antes de liberar el manipulador.")
        pasador.setExpression("Placement.Base.y",f"{-20*s} mm * (1 - Parametros.PasadorApoyoInsertado)")
    m.doc.CH06.Shape=mamparo
    m.doc.recompute()


def datos_estabilizadores():
    # Caja rectangular, carga completa asignada a un solo estabilizador.
    # Se reparte el momento sobre el apoyo fijo de horquilla y el eje.
    d=CONFIGURACION.copy()
    f=d["carga_compresion_por_apoyo_N"]
    b,h,t=14.,16.,2.
    i=(b*h**3-(b-2*t)*(h-2*t)**3)/12
    tension=f*136*h/(2*i)
    # Se exige acero para el tubo resistente si el ensayo cubre la cota de fuerza.
    t_perno=hypot(f*136/38,3**.5*f)/20.1
    t_pasador=3**.5*f*136/(22*2*3.141592653589793*4**2)
    d.update(inercia_perfil_mm4=i,tension_nominal_perfil_MPa=tension,
             limite_fluencia_adoptado_MPa=750.,factor_fluencia_perfil=750/tension,
             tension_equivalente_perno_m6_MPa=t_perno,factor_fluencia_perno_m6=640/t_perno,
             tension_equivalente_pasador_MPa=t_pasador,factor_fluencia_pasador=640/t_pasador,
             carga_mision_bloqueada_antes_de_abrir=True,
             piso="Plano rígido. Certificar apoyo y carga en los dos pies antes del movimiento.")
    return d
