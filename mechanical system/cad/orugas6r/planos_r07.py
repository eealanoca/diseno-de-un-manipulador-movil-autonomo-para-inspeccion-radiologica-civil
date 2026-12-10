"""Genera el anexo A3 y el índice trazable de planos extraídos de FreeCAD."""

import argparse
from collections import Counter
import csv
from datetime import date
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys

from reportlab.lib.colors import HexColor
from reportlab.lib.units import mm
from reportlab.lib.utils import simpleSplit
from reportlab.pdfbase.pdfmetrics import registerFont, stringWidth
from reportlab.pdfbase.ttfonts import TTFont

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from cad.fase7.planos import Planos


TINTA = HexColor("#172835")
LINEA = HexColor("#718494")
SUAVE = HexColor("#c6d0d7")
TEAL = HexColor("#075c60")
FONDO = HexColor("#eef4f5")
ESCALAS = (25, 20, 10, 5, 2, 1, .5, .2, .1, .05, .02, .01)
VISTAS = {
    "alzado": ("ALZADO", "X", "Z"),
    "planta": ("PLANTA", "X", "Y"),
    "lateral": ("LATERAL DERECHO", "Y", "Z"),
    "isometrica": ("ISOMÉTRICA", "", ""),
}
CUADROS = {
    "alzado": (221, 173, 179, 78),
    "planta": (221, 82, 179, 78),
    "lateral": (19, 173, 197, 78),
    "isometrica": (19, 82, 197, 78),
}
REFERENCIAS_INDICE = 29
REFERENCIAS_CILINDROS = 24


def numero(v, cifras=3):
    return f"{round(v,cifras)+0.:.{cifras}f}".rstrip("0").rstrip(".").replace(".", ",") or "0"


def denominador(v):
    return f"1:{numero(v)}" if v >= 1 else f"{numero(1/v)}:1"


def lotes(items, n):
    return (items[i:i+n] for i in range(0, len(items), n))


def fuentes_planos():
    fontconfig = shutil.which("fc-match")
    if fontconfig:
        archivos = []
        for estilo in ("Regular", "Bold"):
            datos = subprocess.check_output([fontconfig, "-f", "%{family}\n%{file}",
                                           f"Times New Roman:style={estilo}"], text=True)
            familia, archivo = datos.splitlines()
            if familia != "Times New Roman" or Path(archivo).suffix.lower() != ".ttf":
                break
            archivos.append(archivo)
        if len(archivos) == 2:
            nombres = ("TimesNewRoman", "TimesNewRoman-Bold")
            for nombre, archivo in zip(nombres, archivos):
                registerFont(TTFont(nombre, archivo))
            return nombres
    return "Times-Roman", "Times-Bold"


class Plano(Planos):
    def __init__(self, salida, revision, fecha):
        super().__init__(salida, fuentes_planos())
        self.c.setTitle(f"{revision} · Planos de ingeniería y lista de materiales")
        self.c.setAuthor("Proyecto AETHER")
        self.c.setSubject("Documentación geométrica nominal a partir del ensamblaje FreeCAD")
        self.revision = revision
        self.fecha = fecha

    def ajustar(self, x, y, contenido, ancho, tam=9, negrita=False, color=TINTA):
        fuente = self.fuente_negrita if negrita else self.fuente
        tam = min(tam, ancho*mm / max(1, stringWidth(contenido, fuente, 1)))
        tam = max(tam, 6.6)
        if stringWidth(contenido, fuente, tam) > ancho * mm:
            while contenido and stringWidth(contenido + "…", fuente, tam) > ancho*mm:
                contenido = contenido[:-1]
            contenido += "…"
        self.texto(x, y, contenido, tam, negrita, color)

    def rotulo(self, x, y, campo, valor, ancho):
        self.texto(x, y+6.1, campo.upper(), 6.7, True, LINEA)
        self.ajustar(x, y, valor, ancho, 11, True)

    def hoja_datos(self, pagina, total, codigo, titulo, clase, escala, *, tomo="ANEXO DE PLANOS"):
        self.c.setStrokeColor(TINTA)
        self.c.setLineWidth(.65)
        self.c.rect(10*mm, 10*mm, 400*mm, 277*mm)
        self.c.setFillColor(FONDO)
        self.c.rect(10*mm, 254*mm, 400*mm, 33*mm, stroke=0, fill=1)
        self.texto(18, 278, "AETHER", 15, True, TEAL)
        self.texto(42, 278, tomo, 9, True, LINEA)
        self.ajustar(18, 263, titulo, 293, 18, True)
        self.ajustar(323, 278, clase.upper(), 80, 8.4, True, TEAL)
        self.texto(323, 271, "DOCUMENTO DE DISEÑO · PARA REVISIÓN", 6.7, False, LINEA)
        self.ajustar(323, 263, codigo, 80, 10, True)
        self.linea(10, 254, 410, 254, TINTA, .6)
        self.c.setFillColor(FONDO)
        self.c.rect(10*mm, 10*mm, 400*mm, 23*mm, stroke=0, fill=1)
        self.linea(10, 33, 410, 33, TINTA, .6)
        for x in (112, 201, 239, 272, 337, 376):
            self.linea(x, 10, x, 33, LINEA, .45)
        self.rotulo(17, 16, "Proyecto / titular", "AETHER · Mecatrónica II", 91)
        self.rotulo(117, 16, "Documento", codigo, 80)
        self.rotulo(207, 16, "Revisión", self.revision[-3:], 25)
        self.rotulo(243, 16, "Escala", escala, 24)
        self.rotulo(278, 16, "Fecha", self.fecha, 55)
        self.rotulo(342, 16, "Unid. / formato", "mm / A3", 29)
        self.rotulo(381, 16, "Hoja", f"{pagina}/{total}", 24)

    def vista_datos(self, nombre, datos, escala, *, dibujar_cotas=True, dibujar_ocultas=True):
        x, y, w, h = CUADROS[nombre]
        (a, b), (d, e) = datos["caja_mm"]
        ancho, alto = (d - a) / escala, (e - b) / escala
        abajo = y + 12 + (h-19-alto)/2
        izquierda = x + 4 + (w-20-ancho)/2
        self.linea(x, y+h-2, x+w, y+h-2, SUAVE, .36)
        rotulo, eje_x, eje_y = VISTAS[nombre]
        self.texto(x, y+h-7, f"{rotulo}   {denominador(escala)}", 7.8, True, TEAL)
        self.c.saveState()
        self.c.setLineCap(1)
        for clase, color, grosor in (("ocultas", LINEA, .27), ("visibles", TINTA, .57)):
            if clase == "ocultas" and not dibujar_ocultas:
                continue
            self.c.setStrokeColor(color)
            self.c.setLineWidth(grosor)
            self.c.setDash(2, 1.5) if clase == "ocultas" else self.c.setDash()
            trazo = self.c.beginPath()
            for arista in datos[clase]:
                for i, (u, v) in enumerate(arista):
                    pu = (izquierda+(u-a)/escala)*mm
                    pv = (abajo+(v-b)/escala)*mm
                    if i == 0:
                        trazo.moveTo(pu, pv)
                    else:
                        trazo.lineTo(pu, pv)
            self.c.drawPath(trazo)
        self.c.restoreState()
        if dibujar_cotas and eje_x:
            if ancho > 4:
                self.cota_x(izquierda, izquierda+ancho, abajo-.2, abajo-5.5, numero(d-a))
            if alto > 4:
                self.cota_y(abajo, abajo+alto, izquierda+ancho, izquierda+ancho+6, numero(e-b))
        if eje_x:
            self.texto(x+1, y+1, f"{eje_x} +H  /  {eje_y} +V", 6.6, False, LINEA)

    def franja(self, y, texto, color=FONDO, altura=7):
        self.c.setFillColor(color)
        self.c.rect(18*mm, y*mm, 384*mm, altura*mm, stroke=0, fill=1)
        self.ajustar(21, y+2.1, texto, 377, 9, True, TEAL)

    def filas_tabla(self, campos, filas, anchos, y=235, altura=6.5, *, enlaces=None):
        self.c.setFillColor(FONDO)
        self.c.rect(18*mm, (y-2.2)*mm, sum(anchos)*mm, 6.2*mm, stroke=0, fill=1)
        for i, fila in enumerate((campos, *filas)):
            x = 18
            for campo, ancho in zip(fila, anchos):
                self.ajustar(x+2, y, str(campo), ancho-4, 8 if i else 7.8, i==0)
                x += ancho
            self.linea(18, y-2.25, x, y-2.25, SUAVE, .31)
            if enlaces and i:
                self.c.linkRect("", enlaces[i-1], (18*mm, (y-2.0)*mm, x*mm, (y+3.3)*mm), thickness=0)
            y -= altura
        return y

    def detalle(self, pieza, pagina, total, extra):
        codigo = pieza["codigo_plano"]
        orto, iso = escalas(pieza["vistas"])
        es_cad_asociado = pieza["clase"] == "Comercial · CAD asociado"
        titulo = (re.sub(r"(?<=proveedor)\d+$", "", pieza["componente"])
                  if es_cad_asociado else pieza["componente"])
        self.hoja_datos(pagina, total, codigo, titulo, pieza["clase"], denominador(orto))
        self.c.bookmarkPage(codigo)
        for vista, trazos in pieza["vistas"].items():
            self.vista_datos(vista, trazos, iso if vista=="isometrica" else orto,
                            dibujar_ocultas=not es_cad_asociado)
        material = f"Material {pieza['material']}  ·  Masa unitaria {numero(pieza['masa_kg'], 5)} kg"
        dimensiones = " × ".join(numero(v) for v in pieza["tamano_mm"])
        self.franja(71, f"{material}  ·  Caja nominal X × Y × Z {dimensiones} mm")
        ids = [p["id"] for p in pieza["unidades"]]
        muestra = ", ".join(ids[:11]) + (" y más en el índice" if len(ids)>11 else "")
        self.ajustar(20, 65, f"Identificación {muestra}  ·  Cantidad en el ensamblaje {len(ids)}", 378, 8.8)
        notas = simpleSplit(pieza["fabricacion_o_referencia"], self.fuente, 8.2, 378*mm)
        for i, nota in enumerate(notas[:2]):
            self.texto(20, 59 - 4*i, nota, 8.2)
        datos_cil = pieza["cilindros_mm"]
        niveles = pieza.get("niveles_mm", {})
        if extra:
            self.texto(20, 49, f"Cotas de superficies interiores · véase hoja {pagina+1} del mismo código.", 8.2)
        elif datos_cil:
            descripcion = " · ".join(describir_cilindro(c) for c in datos_cil)
            self.ajustar(20, 49, descripcion, 271 if pieza["fuente"] else 378, 8.2)
        if pieza["clase"].startswith(("Compra", "Comercial")):
            nota = "Referencia geométrica de compra. Especificación por catálogo."
        elif pieza["clase"].startswith("Reserva"):
            nota = "Envolvente de integración. La especificación del componente requiere una selección de catálogo."
        else:
            nota = "Geometría nominal CAD. Tolerancias y acabado según las notas del modelo o la especificación de fabricación."
        if niveles and not extra:
            if not datos_cil:
                self.ajustar(20, 49, f"Planos interiores · {describir_niveles(niveles)}", 378, 8.2)
            else:
                self.ajustar(170, 44, describir_niveles(niveles), 228, 7.7, color=LINEA)
        if (datos_cil or niveles) and not extra:
            self.texto(20, 44, "Datum de las coordenadas en los mínimos X, Y y Z de la pieza.", 7.7, False, LINEA)
        self.ajustar(20, 39, nota, 378, 8.0, color=LINEA)
        if pieza["fuente"].startswith("https://"):
            self.ajustar(300, 49, "Referencia del proveedor", 102, 8.1, True, TEAL)
            self.c.linkURL(pieza["fuente"], (300*mm, 48*mm, 400*mm, 54*mm), relative=0, thickness=0)
        for i, oem in enumerate(pieza.get("oem", [])):
            x = 270 + 30*i
            self.texto(x, 39, f"CAD · hoja {oem['hoja']}", 7.8, True, TEAL)
            self.c.linkRect("", oem["codigo_plano"], (x*mm, 38*mm, (x+29)*mm, 44*mm), thickness=0)
        self.c.showPage()

    def cotas_internas(self, pieza, datos, pagina, total, indice, cantidad):
        self.hoja_datos(pagina, total, f"{pieza['codigo_plano']}-D{indice:02d}",
                        f"Cotas internas · {pieza['componente']}", "DETALLE DE SUPERFICIES", "N/A")
        self.texto(20, 242, f"Datum en los mínimos X, Y y Z del sólido local. Detalle {indice}/{cantidad}. Todas las cotas en mm.", 9)
        self.filas_tabla(("Superficie", "Dirección axial", "Diámetro nominal", "Centro en el plano transversal",
                          "Coordenada axial inicial", "Coordenada axial final"),
              [(j+1+(indice-1)*REFERENCIAS_CILINDROS, d["eje"], numero(d["diametro_mm"]),
                centro_cilindro(d), numero(d["inicio_mm"]), numero(d["fin_mm"])) for j, d in enumerate(datos)] or
              [("—", "—", "—", "No hay superficies cilíndricas interiores", "—", "—")],
              (39, 44, 51, 93, 78, 79))
        niveles = pieza.get("niveles_mm", {})
        if indice == 1 and niveles:
            self.franja(62, "Cotas de caras planas interiores desde el datum")
            for i, (eje, cotas) in enumerate(niveles.items()):
                self.ajustar(20, 58-5*i, f"{eje}     {' / '.join(numero(v) for v in cotas)}", 378, 8.2)
        self.texto(20, 40, "Los intervalos describen la superficie cilíndrica extraída del CAD. Verifica roscas y acabados en la especificación de la pieza.", 8)
        self.c.showPage()


def escalas(vistas):
    def elegir(nombres):
        def cabe(escala):
            for nombre in nombres:
                (a,b),(x,y) = vistas[nombre]["caja_mm"]
                _,_,w,h = CUADROS[nombre]
                if (x-a)/escala > w-24 or (y-b)/escala > h-24:
                    return False
            return True
        return min(e for e in ESCALAS if cabe(e))
    return elegir(["alzado", "planta", "lateral"]), elegir(["isometrica"])


def centro_cilindro(d):
    return ", ".join(f"{k} {numero(v)}" for k, v in zip("XYZ", d["centro_mm"]) if v is not None)


def describir_cilindro(d):
    diam = numero(d["diametro_mm"])
    return (f"Ø{diam} eje {d['eje']} ({centro_cilindro(d)}), "
            f"{numero(d['inicio_mm'])} a {numero(d['fin_mm'])} axial")


def describir_niveles(niveles):
    return " · ".join(f"{eje} {', '.join(numero(v) for v in cotas)}" for eje, cotas in niveles.items())


def ensamblaje(plano, ens, pagina, total, estiba):
    clave=ens["codigo"]
    orto, iso = escalas(ens["vistas"])
    plano.hoja_datos(pagina, total, clave, ens["titulo"], "ENSAMBLE", denominador(orto))
    plano.c.bookmarkPage(clave)
    plano.c.addOutlineEntry(ens["titulo"], clave, level=0)
    for vista, trazos in ens["vistas"].items():
        plano.vista_datos(vista, trazos, iso if vista=="isometrica" else orto, dibujar_cotas=True)
    xyz = " × ".join(numero(v) for v in ens["dimensiones_mm"])
    plano.franja(71, f"Dimensiones nominales X × Y × Z {xyz} mm  ·  Masa {numero(ens['masa_kg'],4)} kg")
    grupos = [f"{k} ({v})" for k, v in ens["grupos"].items()]
    plano.texto(20, 64, f"{len(ens['ids'])} posiciones CAD · grupos y cantidades", 9, True)
    for i in range(0, len(grupos), 5):
        plano.ajustar(20, 58-i/5*5, "   /   ".join(grupos[i:i+5]), 376, 8.4)
    if clave == "ENS-00":
        plano.texto(20, 39, "Proyección de primer diedro. Posición de estiba con +X en sentido de avance y +Z hacia arriba.", 8.4)
        if estiba:
            cadena = "  /  ".join(f"J{i} {numero(angulo)}°" for i, angulo in enumerate(estiba,1))
            plano.texto(20, 44, f"Postura de montaje  {cadena}", 8.0)
    else:
        plano.texto(20, 39, "Posición del conjunto conservada. Consultar el índice por código CAD para cada plano o ficha.", 8.4)
    plano.c.showPage()


def indices(plano, piezas, pagina, total, cantidad):
    for j, datos in enumerate(lotes(piezas, REFERENCIAS_INDICE), 1):
        codigo = f"IND-{j:02d}"
        plano.hoja_datos(pagina, total, codigo, "Índice de piezas y referencias comerciales", "LISTA DE MATERIALES", "N/A")
        plano.c.bookmarkPage(codigo)
        if j == 1:
            plano.c.addOutlineEntry("Índice de planos y lista de materiales", codigo, level=0)
        plano.texto(20, 243, f"Índice {j}/{cantidad}   ·   Cada fila enlaza con su lámina. El CSV identifica todas las posiciones CAD.", 9)
        filas = [(p["hoja"], p["id"], p["componente"], p["material"], numero(p["masa_kg"],5),
                  len(p["unidades"]), p["grupo"]) for p in datos]
        plano.filas_tabla(("Hoja", "Código CAD", "Denominación", "Material", "kg/unidad", "Unid.", "Grupo ref."),
                          filas, (19, 30, 155, 66, 33, 21, 60),
                          enlaces=[p["codigo_plano"] for p in datos])
        plano.c.showPage()
        pagina += 1
    return pagina


def crear(origen, destino, fecha):
    plano = Plano(destino, origen["revision"], fecha)
    piezas=origen["piezas"]
    ensambles=origen["ensamblajes"]
    referencias_oem=origen.get("referencias_oem", [])
    conteo = Counter(u["id"] for p in piezas for u in p["unidades"])
    if len(conteo)!=origen["total_instancias"] or any(v!=1 for v in conteo.values()):
        raise ValueError("La cobertura de posiciones CAD debe ser completa y única.")
    if set(conteo) != set(ensambles[0]["ids"]):
        raise ValueError("La lista de láminas difiere del ensamble general.")
    n_indices=(len(piezas)+REFERENCIAS_INDICE-1)//REFERENCIAS_INDICE
    extras=[]
    for p in piezas:
        cilindros = p["cilindros_mm"]
        niveles = p.get("niveles_mm", {})
        necesita_detalle = len(cilindros) > 2 or sum(len(c) for c in niveles.values()) > 12
        extras.append((list(lotes(cilindros, REFERENCIAS_CILINDROS)) or [[]]) if necesita_detalle else [])
    pagina=len(ensambles)+n_indices+1
    total_cotas=sum(len(x) for x in extras)
    total=pagina-1+len(piezas)+total_cotas+len(referencias_oem)
    for p, suplementarias in zip(piezas, extras):
        p["hoja"] = pagina
        p["codigo_plano"] = f"{origen['revision']}-{p['id']}"
        pagina += 1+len(suplementarias)
    oem_por_id = {}
    for i, oem in enumerate(referencias_oem, pagina):
        oem["hoja"] = i
        oem["codigo_plano"] = f"{origen['revision']}-{oem['id']}"
        oem_por_id[oem["unidades"][0]["id"]] = oem
    for i, ens in enumerate(ensambles,1):
        ensamblaje(plano,ens,i,total,origen.get("estiba_deg",[]))
    pagina=indices(plano,piezas,len(ensambles)+1,total,n_indices)
    filas=[]
    for p, suplementarias in zip(piezas, extras):
        p["oem"] = [oem_por_id[u["id"]] for u in p["unidades"] if u["id"] in oem_por_id]
        plano.detalle(p,pagina,total,bool(suplementarias))
        if pagina!=p["hoja"]:
            raise AssertionError("Se alteró el orden del índice.")
        for u in p["unidades"]:
            filas.append(dict(id=u["id"], referencia=p["id"], grupo=u["grupo"], hoja=pagina,
                              codigo_plano=p["codigo_plano"], clase=p["clase"], equivalencia=u["equivalencia"],
                              material=p["material"], masa_kg=p["masa_kg"], denominacion=p["componente"],
                              hoja_oem=oem_por_id.get(u["id"], {}).get("hoja", "")))
        pagina += 1
        for j, grupo in enumerate(suplementarias,1):
            plano.cotas_internas(p,grupo,pagina,total,j,len(suplementarias))
            pagina += 1
    for oem in referencias_oem:
        plano.detalle(oem, pagina, total, False)
        pagina += 1
    if pagina-1!=total:
        raise AssertionError("El número de hojas no coincide con el índice.")
    plano.c.save()
    sufijo=origen["revision"][-3:].lower()
    csv_destino=destino.with_name(f"indice_planos_{sufijo}.csv")
    with csv_destino.open("w",encoding="utf-8",newline="") as archivo:
        tabla=csv.DictWriter(archivo,fieldnames=filas[0])
        tabla.writeheader()
        tabla.writerows(filas)
    resumen = sha256()
    with destino.open("rb") as archivo:
        for bloque in iter(lambda: archivo.read(1024 * 1024), b""):
            resumen.update(bloque)
    manifiesto=dict(revision=origen["revision"], fecha=fecha, sha256_cad=origen["sha256_cad"],
                    sha256_bom=origen["sha256_bom"], total_instancias=len(filas), total_fichas=len(piezas),
                    total_ensambles=len(ensambles), total_indices=n_indices, total_hojas=total,
                    total_laminas_cotas=total_cotas, total_laminas_oem=len(referencias_oem),
                    geometria_unica_por_clase=dict(Counter(p["clase"] for p in piezas)),
                    metodologias_de_equivalencia=dict(Counter(f["equivalencia"] for f in filas)),
                    sha256_planos=resumen.hexdigest(), cobertura_pct=100., archivo_planos=destino.name,
                    archivo_indice=csv_destino.name)
    destino.with_name(f"verificacion_planos_{sufijo}.json").write_text(
        json.dumps(manifiesto,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    print(f"{total} hojas · {len(filas)} posiciones CAD trazadas · {len(piezas)} láminas principales.",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("geometria", type=Path, help="JSON con las vistas y cotas extraídas del CAD")
    parser.add_argument("salida", type=Path, help="PDF vectorial A3. El índice y el manifiesto se escriben en la misma carpeta")
    parser.add_argument("--fecha", type=date.fromisoformat, default=date(2026, 12, 1), help="Fecha del cajetín en formato ISO")
    args=parser.parse_args()
    args.salida.parent.mkdir(parents=True,exist_ok=True)
    crear(json.loads(args.geometria.read_text(encoding="utf-8")),args.salida,args.fecha.isoformat())
