"""Presentación de láminas de ingeniería de accionamientos."""

from reportlab.lib import colors
from reportlab.lib.units import mm

from cad.fase7.planos import Planos


class PlanoR03(Planos):
    def hoja(self,pagina,titulo,subtitulo):
        self.c.setTitle("AETHER R03 · Integración de accionamientos")
        self.c.setStrokeColor(colors.HexColor("#b1b8bc"))
        self.c.setLineWidth(.6)
        self.c.rect(11*mm,11*mm,398*mm,275*mm)
        self.c.setFillColor(colors.HexColor("#fff0e3"))
        self.c.rect(11*mm,255*mm,398*mm,31*mm,fill=1,stroke=0)
        self.texto(21,276,"AETHER   /   ACCIONAMIENTOS",10,True,colors.HexColor("#ab4614"))
        self.texto(20,264,titulo,22,True)
        self.texto(258,272,subtitulo,9)
        self.linea(11,255,409,255)
        self.linea(11,33,409,33)
        self.linea(302,11,302,33)
        self.texto(21,23,"AETHER-M07-R03    ·    INTEGRACIÓN MECÁNICA",10,True)
        self.texto(21,16,"Cotas nominales en milímetros. Inspeccionar dibujos del fabricante y tolerancias antes del mecanizado.",8.5)
        self.texto(312,23,f"LÁMINA {pagina} / 03    ·    A3 APAISADO",10,True)
        self.texto(312,16,"30 NOV 2026   /   REVISIÓN 03",8.5)

    def imagen(self,path,x,y,w,h):
        self.c.drawImage(str(path),x*mm,y*mm,w*mm,h*mm,preserveAspectRatio=True,anchor="c")
