"""Extrae el árbol real AR22 de FreeCAD para el submodelo de J5."""

from hashlib import file_digest
import json
from pathlib import Path
import sys

import FreeCAD as app


def exportar(salida):
    archivo = salida / "AETHER-R07.FCStd"
    destino = salida / "simulaciones_criticas/ejes"
    destino.mkdir(parents=True, exist_ok=True)
    with archivo.open("rb") as f:
        huella = file_digest(f, "sha256").hexdigest()
    doc = app.openDocument(str(archivo))
    forma = doc.getObject("AR22").Shape
    assert forma.isValid() and len(forma.Solids) == 1
    ruta = destino / "AR22.step"
    forma.exportStep(str(ruta))
    with ruta.open("rb") as f:
        sha_step = file_digest(f, "sha256").hexdigest()
    doc.recompute()
    app.closeDocument(doc.Name)
    (destino / "geometria_ar22.json").write_text(json.dumps({
        "sha256_cad": huella, "sha256_step": sha_step, "codigo": "AR22",
    }, indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    exportar(Path(sys.argv[1]).resolve())
