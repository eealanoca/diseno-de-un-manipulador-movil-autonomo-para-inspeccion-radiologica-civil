"""Montaje de las geometrías publicadas de LiDAR y cámara."""

from cad.fase7.ensamblaje import Part, V, X, Y, Z, app, caja, cilindro, propiedad
from cad.orugas6r.detalle_base import cambiar
from cad.orugas6r.detalle_pinza import tornillo
from cad.orugas6r.sensores_r05 import CAMARA_X, CAMARA_Z, LIDAR_X, LIDAR_Z, PITCH_CAMARA


FUENTES = {
    "hokuyo-ust-10lx.step": "https://en.reichel-versand.de/HOK-UST-10LX_3d_cad_step.zip",
    "oak-d-lite-enclosure.step": "https://oak-files.fra1.cdn.digitaloceanspaces.com/OAK-D-Lite/DM9095_enclosure.stp",
}


def instalar_sensores_oem_r06(modelo, carpeta):
    nombres = {"NV01", "NV0211", "NV0212", "NV0221", "NV0222", "EQ112"}
    modelo.items[:] = [fila for fila in modelo.items if fila.objeto.Name not in nombres]
    for nombre in nombres:
        modelo.doc.removeObject(nombre)

    lidar = Part.read(str(carpeta / "hokuyo-ust-10lx.step"))
    # Los cables prolongados del STEP vienen rectos. Se conservan en el
    # original y el montaje corta el tramo flexible al final del prensaestopa.
    lidar = lidar.common(caja((-60, -5, -28.80), (120, 80, 70)))
    lidar.Placement = app.Placement(V(LIDAR_X, 0, LIDAR_Z), app.Rotation(Y, Z, X, "ZXY"))
    equipo = cambiar(modelo, "EQ10", lidar, "Hokuyo UST-10LX, cuerpo del STEP publicado", .130)
    equipo.Proceso = "Geometría comercial con cables recortados a la salida del prensaestopa."
    propiedad(equipo, "App::PropertyString", "CADProveedor", FUENTES["hokuyo-ust-10lx.step"])

    placa = caja((174, -28, 170), (88, 56, 2)).cut(caja((178, -4, 170), (28, 8, 2)))
    for i, delta in enumerate((-20, 20), 1):
        x, y = LIDAR_X + delta, delta
        perno = tornillo((x, y, 177.74), -Z, 1.43, 7.74, 2.55, 2.4)
        placa = placa.cut(cilindro((x, y, 169.9), 1.65, 2.2, Z))
        modelo.pieza("Casco", f"NV07{i}", "Tornillo de fijación M3 del LiDAR", perno,
                     "Acero", "metal", "Dos roscas diagonales del cuerpo Hokuyo.")
    cambiar(modelo, "NV02", placa)

    camara = Part.read(str(carpeta / "oak-d-lite-enclosure.step"))
    marco = app.Placement(V(CAMARA_X, 0, CAMARA_Z), app.Rotation(Y, PITCH_CAMARA))
    orientacion = app.Placement(V(), app.Rotation(-Y, Z, -X, "ZXY"))
    camara.Placement = marco * orientacion * app.Placement(V(-41, -11, .077), app.Rotation())
    equipo = cambiar(modelo, "EQ111", camara, "Luxonis OAK-D Lite DM9095, carcasa STEP comercial", .061)
    equipo.Proceso = "STEP del fabricante, con masa publicada de la cámara completa."
    propiedad(equipo, "App::PropertyString", "CADProveedor", FUENTES["oak-d-lite-enclosure.step"])
    modelo.permitir_multisolidos = getattr(modelo, "permitir_multisolidos", set()) | {"EQ10", "EQ111"}

    # Las mordazas de retención se mecanizan a la cara exterior de la carcasa.
    for i in (1, 2):
        bloque = modelo.doc.getObject(f"NV05{i}")
        bloque.Shape = bloque.Shape.cut(camara)
    acceso = next(r for r in modelo.reservas if r["id"] == "07")
    acceso.update(origen_mm=(173, -54, 130), dimensiones_mm=(100, 108, 116),
                  contenido="EQ10 EQ11 NV06")
    modelo.doc.RV07.Shape = caja(acceso["origen_mm"], acceso["dimensiones_mm"])
    modelo.doc.recompute()
