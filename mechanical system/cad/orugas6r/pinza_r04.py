"""Interfaz de agarre positivo para el portacarga inerte de AETHER R04."""

from math import pi

from cad.fase7.ensamblaje import X, Y, caja, cilindro
from cad.orugas6r.detalle_pinza import construir_pinza_detallada, taladros, tornillo
from cad.orugas6r.valores_pinza_r04 import (
    ANCHO_LLAVE_MM, CHAFLAN_LLAVE_MM, HOLGURA_ANCHO_MM, HOLGURA_LONGITUD_MM,
    LONGITUD_LLAVE_MM, MASA_CARGA_KG, PROFUNDIDAD_CAJERA_MM, PROYECCION_LLAVE_MM,
)


INOXIDABLE = "Acero inoxidable 316L"
DENSIDAD_INOX_KG_MM3 = 8.0e-6


def placa_con_llave(tcp, sentido):
    y = 0 if sentido > 0 else -3
    mitad_x, mitad_z = LONGITUD_LLAVE_MM/2, ANCHO_LLAVE_MM/2
    placa = caja((tcp-19, y, -9), (41, 3, 18))
    llave = caja(
        (tcp-mitad_x, -PROYECCION_LLAVE_MM if sentido > 0 else -.05, -mitad_z),
        (LONGITUD_LLAVE_MM, PROYECCION_LLAVE_MM+.05, ANCHO_LLAVE_MM),
    )
    punta = -PROYECCION_LLAVE_MM*sentido
    aristas = [a for a in llave.Edges if abs(a.CenterOfMass.y-punta) < 1e-7]
    llave = llave.makeChamfer(CHAFLAN_LLAVE_MM, aristas)
    placa = placa.fuse(llave).removeSplitter()
    retenciones = [(x, 1.6*sentido, z) for x,z in ((tcp-12,-5),(tcp+15,5))]
    return taladros(placa, retenciones, 1.1, 1.55, Y*sentido)


def modificar(m, codigo, forma, titulo, proceso, masa):
    """Actualiza el sólido y la masa usada por la exportación inercial."""
    fila = next(item for item in m.items if item.objeto.Name == codigo)
    fila.objeto.Shape = forma
    fila.objeto.Label = f"{codigo} · {titulo}"
    fila.objeto.Proceso = proceso
    fila.objeto.MaterialNominal = INOXIDABLE
    fila.objeto.MasaNominalKg = masa
    fila.masa_nominal = masa


def portacarga(m):
    # La tapa se extrae por -X local, hacia arriba en las estaciones.
    carcasa = caja((-28,-60,-40),(58,120,80))
    carcasa = carcasa.cut(caja((-28.05,-58,-38),(56.05,116,76)))
    agujeros = [(y,z) for y in (-44,44) for z in (-35,35)]
    for y,z in agujeros:
        carcasa = carcasa.fuse(cilindro((-28,y,z),3.6,9,X))
        carcasa = carcasa.cut(cilindro((-28.05,y,z),1.25,5.35,X))
    for s in (-1,1):
        reforzado = caja((-14,49 if s>0 else -60,-10),(28,11,20))
        carcasa = carcasa.fuse(reforzado)
        dim_x = LONGITUD_LLAVE_MM+2*HOLGURA_LONGITUD_MM
        dim_z = ANCHO_LLAVE_MM+2*HOLGURA_ANCHO_MM
        y = 60-PROFUNDIDAD_CAJERA_MM if s>0 else -60.05
        carcasa = carcasa.cut(caja((-dim_x/2,y,-dim_z/2),(dim_x,PROFUNDIDAD_CAJERA_MM+.05,dim_z)))

    # Guías longitudinales integradas capturan el lastre sobre el plano YZ.
    # Los apoyos no invaden las cajeras exteriores ni la trayectoria de los tornillos.
    for lado in (-1,1):
        y = 31 if lado>0 else -39
        y_apoyo = 27 if lado>0 else -39
        carcasa = carcasa.fuse(caja((-28,y,-38),(56,8,18.1)))
        carcasa = carcasa.fuse(caja((-28,y,23.9),(56,8,14.1)))
        carcasa = carcasa.fuse(caja((-28,y_apoyo,-38),(56,12,18)))
        carcasa = carcasa.fuse(caja((-28,y_apoyo,24),(56,12,14)))
    carcasa = carcasa.removeSplitter()
    modificar(m,"Pieza",carcasa,"Carcasa del portacarga inerte con dos cajeras reforzadas",
              "316L, mecanizado interior. Dos registros laterales para las llaves de las mordazas.",
              carcasa.Volume*DENSIDAD_INOX_KG_MM3)
    m.grupos["Carga"].Label = "Portacarga y lastre inerte"

    tapa = caja((-30,-60,-40),(2,120,80))
    fija = []
    for y,z in agujeros:
        tapa = tapa.cut(cilindro((-30.05,y,z),1.65,2.1,X))
        tapa = tapa.cut(cilindro((-30.05,y,z),2.75,1.65,X))
        fija.append(tornillo((-23.2,y,z),-X,1.19,5.2,2.63,1.53))
    m.pieza("Carga","PC01","Tapa superior enrasada del portacarga",tapa,INOXIDABLE,"metal",
            "Cuatro cajeados. Desmontaje por el lado superior",tapa.Volume*DENSIDAD_INOX_KG_MM3)
    for i,geometria in enumerate(fija,1):
        m.pieza("Carga",f"PC02{i}","Tornillo M3 enrasado de la tapa",geometria,
                INOXIDABLE,"metal","Rosca por diámetro de núcleo, acceso exterior",
                geometria.Volume*DENSIDAD_INOX_KG_MM3,familia="TOR-PORTACARGA-M3")

    masa_fija = (carcasa.Volume+tapa.Volume+sum(t.Volume for t in fija))*DENSIDAD_INOX_KG_MM3
    area_lastre = 62*44
    area_separador = pi*6**2
    largo = ((MASA_CARGA_KG-masa_fija)/DENSIDAD_INOX_KG_MM3-56*area_separador)/(area_lastre-area_separador)
    if not 0 < largo < 55.5:
        raise ValueError("La masa de misión requiere otro volumen interno de lastre R04")
    lastre = caja((-largo/2,-31,-20),(largo,62,44))
    m.pieza("Carga","PC03","Lastre inerte de ajuste de masa",lastre,INOXIDABLE,"acero",
            "Dimensiones del lastre recalculadas para la masa total de misión",
            lastre.Volume*DENSIDAD_INOX_KG_MM3)
    for i,x in enumerate((-28,largo/2),1):
        separador = cilindro((x,0,0),6,28-largo/2,X)
        m.pieza("Carga",f"PC04{i}","Separador axial del lastre",separador,INOXIDABLE,"metal",
                "Ajuste de largo para retener el lastre entre piso y tapa",
                separador.Volume*DENSIDAD_INOX_KG_MM3)


def construir_pinza_r04(m, tcp, proveedor):
    """Reutiliza las interfaces de brida, accionamiento y guías de R03."""
    construir_pinza_detallada(m,tcp,proveedor)
    for i,s in enumerate((-1,1),1):
        placa = placa_con_llave(tcp,s)
        modificar(m,f"PI08{i}",placa,"Pastilla 316L con llave de retención positiva",
                  "Resalte integral, chaflán de entrada y dos M2,5 desde el dorso.",
                  placa.Volume*DENSIDAD_INOX_KG_MM3)
    portacarga(m)
    m.doc.recompute()
