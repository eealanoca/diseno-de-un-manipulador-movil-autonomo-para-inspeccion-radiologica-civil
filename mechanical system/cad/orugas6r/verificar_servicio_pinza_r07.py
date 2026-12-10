"""Comprueba la retirada axial del Pololu 5703 en el ensamblaje R07."""

import argparse
from hashlib import sha256
import os
from pathlib import Path
import sys

RAIZ = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(RAIZ))

RETIRAR = ("PI19T1", "PI19T2", "PI19", "PI13P", "PI13", "PI15", "PI12T1", "PI12T2")
RECORRIDO_MM = 90.
PASO_MM = .5


def verificar(salida):
    os.environ.setdefault("AETHER_CONFIG_CAD", str(salida / "configuracion_cad.json"))
    from cad.orugas6r.conjunto import Part, V, Y, app, guardar_json
    from cad.orugas6r.geometria import postura_preparacion
    from verificar import UMBRAL, cerca, interferencias, limites

    archivo = salida / "AETHER-R07.FCStd"
    doc = app.openDocument(str(archivo))
    try:
        piezas = {
            objeto.Name: (objeto.Shape.copy(), grupo)
            for grupo in doc.Objects if grupo.TypeId == "App::Part"
            for objeto in grupo.Group if "Codigo" in objeto.PropertiesList
        }
        motor = doc.PI03.Shape
        if any(codigo not in piezas for codigo in RETIRAR):
            raise ValueError("Falta la fijación o el componente de servicio esperado de la pinza.")

        b = motor.BoundBox
        x = (b.XMin + b.XMax) / 2
        radio = max(b.XLength, b.ZLength) / 2 + .025
        punta = doc.PI12.Shape.BoundBox.YMin
        radio_punta = 3.68
        # El cuerpo delantero y el collar ocupan dos envolventes coaxiales.
        # Las cotas se validan contra el STEP montado antes de barrerlas.
        envolventes = [(radio, b.YMin-.01, punta), (radio_punta, punta-.01, b.YMax+.001)]
        envolventes_nominales = [Part.makeCylinder(r, fin-inicio, V(x, inicio, 0), Y)
                                 for r, inicio, fin in envolventes]
        volumen_fuera = motor.cut(envolventes_nominales).Volume
        barridos = {f"barrido{i}": Part.makeCylinder(r, fin-inicio+RECORRIDO_MM,
                    V(x, inicio-RECORRIDO_MM, 0), Y)
                    for i, (r, inicio, fin) in enumerate(envolventes, 1)}
        contorno_barridos = [limites(forma) for forma in barridos.values()]
        posturas = []
        for nombre, destino in (("estiba", None), ("preparacion", postura_preparacion())):
            if destino is not None:
                for i, angulo in enumerate(destino, 2):
                    doc.Parametros.set(f"B{i}", str(angulo))
                doc.recompute()
            inversa = doc.Brida.getGlobalPlacement().inverse()
            obstaculos = {}
            for codigo, (forma, grupo) in piezas.items():
                if codigo == "PI03" or codigo in RETIRAR:
                    continue
                local = forma.copy()
                local.Placement = inversa * grupo.getGlobalPlacement() * local.Placement
                if any(cerca(limites(local), caja) for caja in contorno_barridos):
                    obstaculos[codigo] = local

            cruce_barrido = interferencias(barridos | obstaculos,
                            ((b, codigo) for b in barridos for codigo in obstaculos))
            choques = {}
            posiciones = round(RECORRIDO_MM / PASO_MM) + 1
            for i in range(posiciones):
                avance = i * PASO_MM
                formas = obstaculos | {"PI03": motor.translated(V(0, -avance, 0))}
                for _, codigo, volumen in interferencias(formas, (("PI03", k) for k in obstaculos)):
                    if volumen > choques.get(codigo, [0.])[0]:
                        choques[codigo] = [volumen, avance]
            posturas.append(dict(postura=nombre, candidatas=len(obstaculos), muestras=posiciones,
                                 choques=choques, cruces_barrido_continuo=cruce_barrido))
    finally:
        app.closeDocument(doc.Name)

    datos = dict(archivo=archivo.name, sha256=sha256(archivo.read_bytes()).hexdigest(),
                 pieza="Pololu 5703 · PI03", quitar=RETIRAR, marco="Brida",
                 traslacion_mm=[0., -RECORRIDO_MM, 0.], paso_mm=PASO_MM,
                 umbral_volumen_mm3=UMBRAL, volumen_fuera_envolventes_mm3=volumen_fuera,
                 envolventes_locales_mm=[dict(radio_mm=r, y_inicio_mm=inicio, y_fin_mm=fin)
                                        for r, inicio, fin in envolventes], posturas=posturas)
    guardar_json(salida / "verificacion_servicio_pololu_r07.json", datos)
    if volumen_fuera > UMBRAL or any(f["choques"] or f["cruces_barrido_continuo"] for f in posturas):
        raise ValueError("La verificación de retirada axial del Pololu requiere revisar las holguras.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida", type=Path, help="Directorio con el CAD y la configuración R07")
    args = parser.parse_args()
    verificar(args.salida.resolve())


if __name__ == "__main__":
    main()
