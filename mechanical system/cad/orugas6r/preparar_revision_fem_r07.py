"""Exporta las superficies nativas para la ampliación estructural R07."""

import argparse
from pathlib import Path

import FreeCAD as app
import Part

from exportar_brazo_3d_r07 import exportar


PIEZAS = ("CH01", "CH03I", "CH03D", "TA02", "SU04", "AR032", "AR20", "AR23", "PI01",
          "PI09", "PI12", "AB6R", "R7AIA", "R7AIB", "R7ADA", "R7ADB")


def preparar(salida):
    cad = salida / "AETHER-R07.FCStd"
    destino = salida / "volumen3d/revision/cad"
    exportar(cad, destino, (*PIEZAS, "AR22"))
    doc = app.openDocument(str(cad))
    try:
        for codigo in PIEZAS:
            doc.getObject(codigo).Shape.exportBrep(str(destino / f"{codigo}.brep"))
        eje = doc.getObject("AR22").Shape
        # Modelo de sensibilidad. El CAD registrado tiene fondo y extremos vivos.
        for radio in (.25, .40, .60):
            fresa = Part.makeBox(5, 7.35, 5, app.Vector(5, 39, -2.5))
            fresa = fresa.makeFillet(radio, fresa.Edges)
            trozo = Part.makeCylinder(7.5, 46.85 - 28, app.Vector(0, 28, 0), app.Vector(0, 1, 0))
            original = eje.common(Part.makeBox(25, 18.85, 25, app.Vector(-12.5, 28, -12.5)))
            forma = trozo.cut(fresa).removeSplitter()
            if not forma.isValid() or len(forma.Solids) != 1 or abs(forma.Volume/original.Volume - 1) > .005:
                raise ValueError(f"El submodelo redondeado R{radio:g} perdió coherencia con AR22.")
            forma.exportBrep(str(destino / f"AR22_cuello_{radio:.2f}.brep"))
            raiz=Part.makeBox(25,18.85,25,app.Vector(-12.5,28,-12.5))
            modelo=eje.cut(raiz).fuse(forma).removeSplitter()
            if not modelo.isValid() or len(modelo.Solids)!=1:
                raise ValueError(f"El eje completo R{radio:g} debe conservar un solo sólido.")
            modelo.exportBrep(str(destino / f"AR22_completo_{radio:.2f}.brep"))
    finally:
        app.closeDocument(doc.Name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida", type=Path)
    preparar(parser.parse_args().salida.resolve())
