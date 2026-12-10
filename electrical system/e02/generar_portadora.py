"""Genera una primera portadora editable en KiCad a partir del plano Cincon."""
from pathlib import Path

CARPETA = Path(__file__).resolve().parent
REDES = ("", "BAT_P", "BAT_R", "V24", "RET24", "ON", "TRIM")
ANCHO, ALTO = 90, 73
# Vista desde componentes, reflejada horizontalmente respecto al plano inferior
# de la página 10. Los números 3 y 10 carecen de terminal en esta variante.
PIN = {
    1:(69.13,54.28,1), 2:(69.13,44.12,5), 4:(69.13,18.72,2),
    5:(20.87,18.72,4), 6:(20.87,28.88,4), 7:(20.87,36.50,6),
    8:(20.87,44.12,3), 9:(20.87,54.28,3),
}


def pad(n,x,y,net,dia,taladro,metal=True):
    if not metal:
        return f'(pad "" np_thru_hole circle (at {x} {y}) (size {dia} {dia}) (drill {taladro}) (layers "*.Cu" "*.Mask"))'
    forma="rect" if n==1 else "circle"
    return (f'(pad "{n}" thru_hole {forma} (at {x} {y}) (size {dia} {dia}) '
            f'(drill {taladro}) (layers "*.Cu" "*.Mask") (net {net} "{REDES[net]}"))')


def huella(ref,nombre,xy,pads,frontera=None):
    x,y=xy
    d=(f'(footprint "{nombre}" (layer "F.Cu") (at {x} {y}) '
       f'(fp_text reference "{ref}" (at 0 -4) (layer "F.SilkS") (effects (font (size 1 1) (thickness .15)))) '
       f'(fp_text value "{nombre}" (at 0 4) (layer "F.Fab") (effects (font (size 1 1) (thickness .15)))) ')
    if frontera:
        a,b,c,e=frontera
        d+=f'(fp_rect (start {a} {b}) (end {c} {e}) (stroke (width .15) (type default)) (fill none) (layer "F.Fab")) '
    return d+" ".join(pads)+')'


def generar():
    lineas=[
        '(kicad_pcb (version 20240108) (generator "AETHER_E02")',
        '(general (thickness 1.6)) (paper "A4")',
        '(title_block (title "Portadora CHB500W | AETHER E02") (date "2026-12-01") (rev "E02-borrador"))',
        '(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (36 "B.SilkS" user "b.silkscreen") '
        '(37 "F.SilkS" user "f.silkscreen") (38 "B.Mask" user) (39 "F.Mask" user) '
        '(44 "Edge.Cuts" user) (49 "F.Fab" user))',
        '(setup (pad_to_mask_clearance 0))',
        *(f'(net {i} "{n}")' for i,n in enumerate(REDES)),
        f'(gr_rect (start 0 0) (end {ANCHO} {ALTO}) (stroke (width .05) (type default)) (fill none) (layer "Edge.Cuts"))',
    ]
    p=[]
    for n,(x,y,k) in PIN.items():
        grande=n in (1,4,5,9)
        p.append(pad(n,x,y,k,4.8 if grande else 2.8,2.4 if grande else 1.4))
    for x in (20.87,69.13):
        for y in (11.10,61.90):
            p.append(pad(0,x,y,0,3.5,3.5,False))
    lineas.append(huella("U1","CHB500W-24S24N",(0,0),p,(16.05,6.0,73.95,67.0)))
    for ref,x,y,k in (("J1+",82,54.28,1),("J1-",82,18.72,2),("J2+",8,54.28,3),("J2-",8,18.72,4)):
        lineas.append(huella(ref,"PTH_conductor_Alta_Corriente",(x,y),[pad(1,0,0,k,6.4,3.2)]))
    lineas.append(huella("J3","Permiso_Contacto_Seco",(63,27),[pad(1,0,0,5,2.9,1.3),pad(2,0,-4,2,2.9,1.3)]))
    lineas.append(huella("J4","C1_externo_2200uF_100V",(75,36.5),
                        [pad(1,0,5,1,3.1,1.25),pad(2,0,-5,2,3.1,1.25)]))
    lineas.append(huella("C2","Salida_10uF_50V",(8,37),
                        [pad(1,0,5,3,2.7,1.0),pad(2,0,-5,4,2.7,1.0)]))
    lineas.append(huella("C3","Salida_1uF_50V",(12,37),
                        [pad(1,0,5,3,2.7,1.0),pad(2,0,-5,4,2.7,1.0)]))
    tramos = [
        (1,(69.13,54.28),(82,54.28),5.0),(2,(69.13,18.72),(82,18.72),5.0),
        (3,(20.87,54.28),(8,54.28),5.0),(4,(20.87,18.72),(8,18.72),5.0),
    ]
    for net,a,b,w in tramos:
        for lado in ("F.Cu","B.Cu"):
            lineas.append(segmento(net,a,b,w,lado))
    auxiliares = [
        (1,(77,54.28),(77,41.5)),(1,(77,41.5),(75,41.5)),
        (2,(75,18.72),(75,31.5)),
        (2,(69.13,18.72),(63,18.72)),(2,(63,18.72),(63,23)),
        (3,(20.87,44.12),(20.87,54.28)),(4,(20.87,28.88),(20.87,18.72)),
        (3,(20.87,44.12),(12,42)),(3,(12,42),(8,42)),
        (4,(20.87,28.88),(12,32)),(4,(12,32),(8,32)),
    ]
    lineas.extend(segmento(n,a,b,.65,"B.Cu") for n,a,b in auxiliares)
    for a,b in (((69.13,44.12),(63,42)),((63,42),(63,27))):
        lineas.append(segmento(5,a,b,.65,"F.Cu"))
    lineas.append(')')
    ruta = CARPETA/"portadora_e02.kicad_pcb"
    ruta.write_text("\n".join(lineas)+"\n")
    assert all(0<x<ANCHO and 0<y<ALTO for x,y,k in PIN.values())
    assert ruta.read_text().count("(")==ruta.read_text().count(")")
    print(ruta)


def segmento(net,a,b,w,lado):
    return f'(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width {w}) (layer "{lado}") (net {net}))'


if __name__=="__main__":
    generar()
