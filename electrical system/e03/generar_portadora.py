"""Genera el esquema, PCB y bibliotecas locales de la portadora E03."""
from dataclasses import dataclass
import json
from pathlib import Path
from uuid import uuid5, NAMESPACE_URL

HERE = Path(__file__).resolve().parent
OUT = HERE / "portadora"
PROJECT = "portadora_e03"
LIB = "Aether"
APP = "https://www.cincon.com/productdownload/CHB500W-series-application-note.pdf"
MURATA = "https://ds.murata.com/simsurfing/mlcc.html?partnumbers=%5B%22GRM31CR71H105KA61%22%5D"
KEMET = "https://search.kemet.com/component-documentation/download/specsheet/T598D106M050ATW090"
TRIM_NC = "unconnected-(U1-TRIM-Pad7)"
NETS = ["BAT_P", "BAT_R", "V24", "RET24", "ON", TRIM_NC]


def net_name(name):
    return name if name == TRIM_NC else f"/{name}"
CODE = {name: i for i, name in enumerate(NETS, 1)}
TITLE = '(title_block (title "AETHER | Portadora de potencia") (date "2026-12-01") (rev "E03") (company "Proyecto AETHER"))'


def uid(value):
    return str(uuid5(NAMESPACE_URL, f"aether/portadora/e03/{value}"))


def quoted(value):
    return json.dumps(value, ensure_ascii=False)


def pos(*values):
    return " ".join(f"{v:.4f}".rstrip("0").rstrip(".") for v in values)


@dataclass(frozen=True)
class Pin:
    n: int
    label: str
    net: str | None
    kind: str = "passive"


@dataclass(frozen=True)
class Pad:
    n: int
    x: float
    y: float
    w: float
    h: float
    drill: float = 0
    shape: str = "circle"

    def make(self, key, net=None):
        if self.n == 0:
            type_ = "np_thru_hole"
        else:
            type_ = "thru_hole" if self.drill else "smd"
        layers = '"*.Cu" "*.Mask"' if self.drill else '"F.Cu" "F.Paste" "F.Mask"'
        drill = f"(drill {self.drill})" if self.drill else ""
        connection = f'(net {CODE[net]} "{net_name(net)}")' if net else ""
        return (f'(pad "{self.n or ""}" {type_} {self.shape} (at {pos(self.x,self.y)}) '
                f'(size {pos(self.w,self.h)}) {drill} (layers {layers}) {connection} '
                f'(uuid "{uid(key)}"))')


@dataclass(frozen=True)
class Component:
    ref: str
    symbol: str
    value: str
    sch: tuple
    pcb: tuple | None
    pins: tuple
    pads: tuple = ()
    body: tuple = ()
    url: str = ""

    @property
    def footprint(self):
        return f"{LIB}:{self.symbol}" if self.pcb else ""


def pth(n, x, y, size, drill, shape="circle"):
    return Pad(n, x, y, size, size, drill, shape)


PARTS = (
    Component("U1", "Cincon_CHB500W", "CHB500W-24S24N", (147.32, 78.74), (45, 36.50),
       (Pin(1, "VIN+", "BAT_P", "power_in"), Pin(2, "ON#", "ON", "input"),
        Pin(4, "VIN-", "BAT_R", "power_in"), Pin(9, "+V", "V24", "power_out"),
        Pin(8, "+S", "V24", "input"), Pin(7, "TRIM", TRIM_NC, "input"),
        Pin(6, "-S", "RET24", "input"), Pin(5, "-V", "RET24", "power_out")),
       tuple(pth(n,x,y,4.8,2.4,"rect" if n==1 else "circle") if n in (1,4,5,9)
             else pth(n,x,y,2.8,1.4)
             for n,x,y in ((1,24.13,17.78),(2,24.13,7.62),(4,24.13,-17.78),
                           (5,-24.13,-17.78),(6,-24.13,-7.62),(7,-24.13,0),
                           (8,-24.13,7.62),(9,-24.13,17.78))) +
       tuple(pth(0,x,y,3.5,3.5) for x in (-24.13,24.13) for y in (-25.4,25.4)),
       (-28.95,-30.5,28.95,30.5), APP),
    Component("J1", "Terminal_cable_4mm", "Bateria protegida", (50.8,66.04), (82,36.5),
       (Pin(1, "+", "BAT_P"), Pin(2, "-", "BAT_R")),
       (pth(1,0,17.78,7.0,4.0,"rect"), pth(2,0,-17.78,7.0,4.0)), (-4,-22,4,22)),
    Component("J2", "Terminal_cable_4mm", "Bus aislado 24 V", (246.38,66.04), (8,36.5),
       (Pin(1, "+", "V24"), Pin(2, "-", "RET24")),
       (pth(1,0,17.78,7.0,4.0,"rect"), pth(2,0,-17.78,7.0,4.0)), (-4,-22,4,22)),
    Component("J3", "Cable_permiso", "Contacto seco NO", (50.8,96.52), (82,31),
       (Pin(1, "ON#", "ON"), Pin(2, "VIN-", "BAT_R")),
       (pth(1,0,2,2.9,1.3,"rect"), pth(2,0,-2,2.9,1.3)), (-2,-3.75,2,3.75)),
    Component("J4", "Cable_capacidad", "C1 externo 2200 uF / 100 V", (50.8,127), (82,42.5),
       (Pin(1, "+", "BAT_P"), Pin(2, "-", "BAT_R")),
       (pth(1,0,5,3.1,1.25,"rect"), pth(2,0,-5,3.1,1.25)), (-2,-7,2,7)),
    Component("C2", "MLCC_1210", "GRM31CR71H105KA61L", (246.38,96.52), (7.9,28.0),
       (Pin(1, "+", "V24"), Pin(2, "-", "RET24")),
       (Pad(1,0,1.35,2.7,1.4,shape="rect"), Pad(2,0,-1.35,2.7,1.4,shape="rect")),
       (-1.25,-1.6,1.25,1.6), MURATA),
    *tuple(Component(f"C{i}", "Tantalio_7343", "T598D106M050ATW090", (246.38,96.52+(i-2)*25.4), (7.9,y),
       (Pin(1, "+", "V24"), Pin(2, "-", "RET24")),
       (Pad(1,0,2.94,2.8,2.05,shape="rect"), Pad(2,0,-2.94,2.8,2.05,shape="rect")),
       (-2.15,-3.65,2.15,3.65), KEMET) for i,y in ((3,37),(4,46))),
    Component("#FLG01", "Bandera_Alimentacion", "PWR_FLAG", (97.79,121.92), None,
       (Pin(1, "Alim.", "BAT_P", "power_out"),)),
    Component("#FLG02", "Bandera_Alimentacion", "PWR_FLAG", (97.79,137.16), None,
       (Pin(1, "Alim.", "BAT_R", "power_out"),)),
)

# Pads de C2, C3 y C4 con la misma polaridad. Las derivaciones negativas
# se conectan en B.Cu a través de una vía por capacitor.
STITCH = [(13.0,26.65,"RET24"), (13.0,34.06,"RET24"), (13.0,43.06,"RET24")]
TOP = [
    ("BAT_P",5,(69.13,54.28),(82,54.28)),
    ("BAT_R",5,(69.13,18.72),(82,18.72)),
    ("V24",5,(20.87,54.28),(8,54.28)),
    ("RET24",5,(20.87,18.72),(8,18.72)),
    ("ON",.65,(69.13,44.12),(73,40.25),(79,33),(82,33)),
    ("V24",.80,(8,54.28),(5.8,52.08),(5.8,49.94),(7.9,48.94)),
    ("V24",.80,(5.8,49.94),(4.7,48.84),(4.7,41.54),(7.9,39.94)),
    ("V24",.80,(4.7,41.54),(4.7,30.95),(7.9,29.35)),
    *[("RET24",.50,(7.9,y),(13.0,y)) for _,y,_ in STITCH],
]
BOTTOM = [
    ("BAT_P",5,(69.13,54.28),(82,54.28)),
    ("BAT_R",5,(69.13,18.72),(82,18.72)),
    ("V24",5,(20.87,54.28),(8,54.28)),
    ("RET24",5,(20.87,18.72),(13,18.72),(8,18.72)),
    ("BAT_P",1.0,(82,54.28),(82,47.5)),
    ("BAT_R",1.0,(82,18.72),(82,29)),
    ("BAT_R",1.0,(82,29),(86,31),(86,36),(82,37.5)),
    ("V24",.65,(20.87,54.28),(20.87,44.12)),
    ("RET24",.65,(20.87,18.72),(20.87,28.88)),
    ("RET24",.75,(13,18.72),*((x,y) for x,y,_ in STITCH)),
]


def write(name, text):
    (OUT / name).write_text(text + "\n", encoding="utf-8")


def outline(coords, layer, width, identity):
    return (f'(fp_rect (start {pos(*coords[:2])}) (end {pos(*coords[2:])}) '
            f'(stroke (width {width}) (type solid)) (fill none) '
            f'(layer "{layer}") (uuid "{uid(identity)}"))')


def footprint_body(part, key, is_board):
    x1,y1,x2,y2 = part.body
    ref_origin = {
        "Cincon_CHB500W": (0,-32), "Terminal_cable_4mm": (0,-23.5), "Cable_permiso": (4.5,0),
        "Cable_capacidad": (4.5,0), "MLCC_1210": (4.8,0), "Tantalio_7343": (4.8,0)
    }[part.symbol]
    text = []
    for role, value, x, y, layer in (
        ("Reference", part.ref if is_board else "REF**",*ref_origin,"F.SilkS"),
        ("Value", part.value if is_board else part.symbol,0,0,"F.Fab"),
        ("Datasheet", part.url,0,0,"F.Fab"),
        ("Description", "Portadora AETHER E03",0,0,"F.Fab")):
        hidden = "(hide yes)" if role in ("Datasheet","Description") else ""
        text.append(f'(property "{role}" {quoted(value)} (at {x} {y} 0) (layer "{layer}") {hidden} '
                    f'(effects (font (size .90 .90) (thickness .15))) (uuid "{uid(key+role)}"))')
    margin = .30 if part.symbol not in ("MLCC_1210", "Tantalio_7343") else .5
    if part.symbol == "Terminal_cable_4mm":
        for pad in part.pads:
            d = pad.w / 2
            span = (-d,pad.y-d,d,pad.y+d)
            court = (-d-margin,pad.y-d-margin,d+margin,pad.y+d+margin)
            text.append(outline(span, "F.Fab", .12, key+f"fab{pad.n}"))
            text.append(outline(court, "F.CrtYd", .05, key+f"court{pad.n}"))
    else:
        text.append(outline(part.body, "F.Fab", .12, key+"fab"))
        text.append(outline((x1-margin,y1-margin,x2+margin,y2+margin), "F.CrtYd", .05, key+"court"))
    attr = "smd" if part.ref.startswith("C") else "through_hole"
    text.append(f'(attr {attr})')
    pins = {pin.n: pin.net for pin in part.pins}
    text.extend(p.make(f"{key}/pad/{i}", pins[p.n] if is_board and p.n else None)
                for i,p in enumerate(part.pads))
    return "\n".join(text)


def board():
    lines = ['(kicad_pcb (version 20241229) (generator "aether")',
             '(general (thickness 1.6)) (paper "A4")', TITLE,
             '(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (34 "B.Paste" user) '
             '(35 "F.Paste" user) (36 "B.SilkS" user "B.Silkscreen") '
             '(37 "F.SilkS" user "F.Silkscreen") (38 "B.Mask" user) (39 "F.Mask" user) '
             '(44 "Edge.Cuts" user) (47 "F.CrtYd" user) (49 "F.Fab" user))',
             '''(setup
                (stackup
                    (layer "F.SilkS" (type "Top Silk Screen"))
                    (layer "F.Paste" (type "Top Solder Paste"))
                    (layer "F.Mask" (type "Top Solder Mask") (thickness .01))
                    (layer "F.Cu" (type "copper") (thickness .07))
                    (layer "dielectric 1" (type "core") (thickness 1.44) (material "FR4") (epsilon_r 4.5) (loss_tangent .02))
                    (layer "B.Cu" (type "copper") (thickness .07))
                    (layer "B.Mask" (type "Bottom Solder Mask") (thickness .01))
                    (layer "B.Paste" (type "Bottom Solder Paste"))
                    (layer "B.SilkS" (type "Bottom Silk Screen"))
                    (copper_finish "ENIG"))
                (pad_to_mask_clearance 0) (allow_soldermask_bridges_in_footprints no))''',
             *(f'(net {n} "{net_name(name)}")' for name,n in CODE.items()),
             f'(gr_rect (start 0 0) (end 90 73) (stroke (width .05) (type solid)) '
             f'(fill none) (layer "Edge.Cuts") (uuid "{uid("edge")}"))']
    for part in PARTS:
        if not part.pcb:
            continue
        lines.append(f'(footprint "{part.footprint}" (layer "F.Cu") (at {pos(*part.pcb)}) '
                     f'(uuid "{uid(part.ref+"pcb")}") (path "/{uid("root")}/{uid(part.ref)}") '
                     f'\n{footprint_body(part,part.ref,True)}\n)')
    for layer, traces in (("F.Cu", TOP), ("B.Cu", BOTTOM)):
        for i,(net,w,*points) in enumerate(traces):
            for j,(a,b) in enumerate(zip(points,points[1:])):
                lines.append(f'(segment (start {pos(*a)}) (end {pos(*b)}) (width {w}) '
                             f'(layer "{layer}") (net {CODE[net]}) (uuid "{uid(f"{layer}{i}-{j}")}"))')
    for i,(x,y,net) in enumerate(STITCH):
        lines.append(f'(via (at {pos(x,y)}) (size .85) (drill .4) (layers "F.Cu" "B.Cu") '
                     f'(net {CODE[net]}) (uuid "{uid(f"via{i}")}"))')
    marks = (("AETHER | PC01 | E03",45,69.3), ("BAT +",82,60.3), ("BAT -",82,24.7),
             ("24 V +",8,60.3), ("0 V",8,24.0), ("C1 +",77.3,47.5),
             ("ON",77.3,33), ("+ C3",16.5,36.5), ("+ C4",16.5,47))
    for i,(label,x,y) in enumerate(marks):
        lines.append(f'(gr_text "{label}" (at {x} {y}) (layer "F.SilkS") '
                     f'(effects (font (size .98 .98) (thickness .15))) (uuid "{uid(f"marca{i}")}"))')
    write(f"{PROJECT}.kicad_pcb", "\n".join(lines)+")")


def effects(size=1.27, hide=False, justify=""):
    align = f"(justify {justify})" if justify else ""
    hidden = "(hide yes)" if hide else ""
    return f'(effects (font (size {size} {size})) {hidden} {align})'


def property_(key, val, x, y, hide=False):
    return f'(property "{key}" {quoted(val)} (at {pos(x,y)} 0) {effects(hide=hide)})'


def terminals(part):
    if part.ref == "U1":
        return [(side, height) for side,height in (
            (-1,5.08),(-1,0),(-1,-5.08),(1,5.08),(1,2.54),(1,0),(1,-2.54),(1,-5.08))]
    if part.ref.startswith("#"):
        return [(-1,0)]
    return [(-1,1.27),(-1,-1.27)]


def lib_symbol(part, qualified=False):
    name = f"{LIB}:{part.symbol}" if qualified else part.symbol
    ref = "#FLG" if part.ref.startswith("#") else part.ref[0]
    props = [property_("Reference",ref,0,8.89),
             property_("Value",part.symbol,0,6.35),
             property_("Footprint",part.footprint,0,0,True),
             property_("Datasheet",part.url,0,0,True),
             property_("Description","Portadora AETHER E03",0,0,True)]
    h = 6.35 if part.ref == "U1" else 2.54
    box = (f'(rectangle (start -11.43 {h}) (end 11.43 {-h}) '
           f'(stroke (width .254) (type default)) (fill (type background)))')
    body = []
    for pin,(side,y) in zip(part.pins,terminals(part)):
        body.append(f'(pin {pin.kind} line (at {pos(side*13.97,y)} {0 if side<0 else 180}) '
                    f'(length 2.54) (name {quoted(pin.label)} {effects(1.05)}) '
                    f'(number "{pin.n}" {effects(.9)}))')
    meta = '(in_bom no) (on_board no)' if part.pcb is None else '(in_bom yes) (on_board yes)'
    return (f'(symbol "{name}" (pin_names (offset .65)) {meta} '
            + "\n".join(props) + f'(symbol "{part.symbol}_0_1" {box}) '
            + f'(symbol "{part.symbol}_1_1" {" ".join(body)}))')


def schematic():
    library = {part.symbol: part for part in reversed(PARTS)}
    write("Aether.kicad_sym", '(kicad_symbol_lib (version 20241209) (generator "aether")\n'
          + "\n".join(lib_symbol(part) for part in library.values()) + ")")
    lines = ['(kicad_sch (version 20250114) (generator "aether")',
             f'(uuid "{uid("root")}")', '(paper "A4")', TITLE,
             '(lib_symbols\n'+"\n".join(lib_symbol(part,True) for part in library.values())+")"]
    for part in PARTS:
        x,y = part.sch
        attrs = "(in_bom yes) (on_board yes)" if part.pcb else "(in_bom no) (on_board no)"
        h = 6.35 if part.ref == "U1" else 2.54
        vals = [("Reference",part.ref,y-h-4.1,False), ("Value",part.value,y-h-1.7,False),
                ("Footprint",part.footprint,y,True), ("Datasheet",part.url,y,True),
                ("Description","Portadora AETHER E03",y,True)]
        props = [property_(k,v,x,y_,hide) for k,v,y_,hide in vals]
        ids = [f'(pin "{pin.n}" (uuid "{uid(part.ref+str(pin.n))}"))' for pin in part.pins]
        lines.append(f'(symbol (lib_id "{LIB}:{part.symbol}") (at {pos(x,y)} 0) (unit 1) '
                     f'{attrs} (dnp no) (uuid "{uid(part.ref)}") '+" ".join(props+ids)
                     +f'(instances (project "{PROJECT}" (path "/{uid("root")}" '
                       f'(reference "{part.ref}") (unit 1)))))')
        for pin,(side,height) in zip(part.pins,terminals(part)):
            a = x+side*13.97,y-height
            b = a[0]+side*10.16,a[1]
            key = f"{part.ref}:{pin.n}"
            if pin.net == TRIM_NC:
                lines.append(f'(no_connect (at {pos(*a)}) (uuid "{uid(key+"NC")}"))')
                continue
            lines.append(f'(wire (pts (xy {pos(*a)}) (xy {pos(*b)})) '
                         f'(stroke (width 0) (type default)) (uuid "{uid(key+"cable")}"))')
            lx = b[0]
            lines.append(f'(label "{pin.net}" (at {pos(lx,b[1])} 0) '
                         f'{effects(1.05,justify="left bottom")} (uuid "{uid(key+"red")}"))')
    captions = [("AETHER | CONVERSION AISLADA DE 24 V",30.48,30.48,2.54),
                ("Entrada y permiso",30.48,48.26,1.8),
                ("Convertidor y sensado local",116.84,48.26,1.8),
                ("Salida y desacoplo",218.44,48.26,1.8),
                ("J1: desde F1 y BMS. J3: cerrar para habilitar U1. Abrir al perder permiso.",
                 30.48,157.48,1.16),
                ("J4: C1 externo TDK B41231B9228M060, 2200 uF / 100 V.",
                 30.48,162.56,1.16),
                ("C3 // C4: 20 uF nominales y ESR max. 45 mOhm. TRIM abierto.",
                 30.48,167.64,1.16)]
    for i,(label,x,y,size) in enumerate(captions):
        lines.append(f'(text {quoted(label)} (at {pos(x,y)} 0) {effects(size,justify="left")} '
                     f'(uuid "{uid(f"texto{i}")}"))')
    lines.append(f'(sheet_instances (path "/" (page "1")))')
    write(f"{PROJECT}.kicad_sch", "\n".join(lines)+")")


def main():
    (OUT / "Aether.pretty").mkdir(parents=True, exist_ok=True)
    for part in {part.symbol:part for part in PARTS if part.pcb}.values():
        write(f"Aether.pretty/{part.symbol}.kicad_mod",
              f'(footprint "{part.symbol}" (version 20241229) (generator "aether") (layer "F.Cu") '
              +footprint_body(part,part.symbol,False)+")")
    for kind,libtype,file in (("sym","KiCad","Aether.kicad_sym"),("fp","KiCad","Aether.pretty")):
        write(f"{kind}-lib-table", f'({kind}_lib_table (version 7) '
              f'(lib (name "Aether") (type "{libtype}") (uri "${{KIPRJMOD}}/{file}") '
              '(options "") (descr "Componentes portadora AETHER E03")))')
    project = {"meta": {"filename": PROJECT+".kicad_pro", "version": 1},
               "board": {"design_settings": {"drc_exclusions": [], "rules": {
                   "min_clearance": .25, "min_track_width": .30, "min_through_hole_diameter": .35,
                   "min_via_diameter": .70, "min_copper_edge_clearance": .50}}},
               "libraries": {"pinned_footprint_libs": ["Aether"], "pinned_symbol_libs": ["Aether"]}}
    write(PROJECT+".kicad_pro", json.dumps(project, indent=2))
    write(PROJECT+".kicad_dru", """(version 1)
(rule "Separación entre primario y secundario"
  (condition "((A.NetName == '/BAT_P' || A.NetName == '/BAT_R' || A.NetName == '/ON') && (B.NetName == '/V24' || B.NetName == '/RET24')) || ((B.NetName == '/BAT_P' || B.NetName == '/BAT_R' || B.NetName == '/ON') && (A.NetName == '/V24' || A.NetName == '/RET24'))")
  (constraint clearance (min 3.2mm)))""")
    schematic()
    board()


if __name__ == "__main__":
    main()
