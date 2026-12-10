"""Exporta y coteja el ensamblaje R07 en la postura de demanda máxima en J6."""

import argparse
import csv
from hashlib import file_digest
import json
import re
from pathlib import Path
from shutil import copy2
from tempfile import TemporaryDirectory
from time import monotonic

import FreeCAD as app
import Import
import Part


RAIZ = Path(__file__).resolve().parents[3]
NOMBRE = "AETHER_R07_impacto_86ms"
TOL_EJE_MM = 1e-7
TOL_VOLUMEN_MM3 = 1e-6


def huella(ruta):
    with ruta.open("rb") as f:
        return file_digest(f, "sha256").hexdigest()


def leer_json(ruta):
    return json.loads(ruta.read_text(encoding="utf-8"))


def escribir_json(ruta, datos):
    ruta.write_text(json.dumps(datos, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def vector(v):
    return [float(c) for c in v]


def colocar_postura(doc, caso):
    for i, q in enumerate(caso["q_deg"], 2):
        doc.Parametros.set(f"B{i}", str(q))
    doc.Parametros.set("B8", "120 mm")
    doc.Parametros.set("B13", "0")
    doc.Parametros.set("B14", "0")
    doc.recompute()
    if any("Invalid" in obj.State or "Error" in obj.State for obj in doc.Objects):
        raise ValueError("El CAD contiene objetos con error al adoptar la postura crítica.")
    p = doc.Carga.getGlobalPlacement().Base
    ref = app.Vector(*caso["cargas"]["Carga"]["origen_mm"])
    error = (p-ref).Length
    if error > .001:
        raise ValueError(f"La postura se desvía {error:g} mm del modelo DH.")
    return error


def mundial(obj):
    forma = obj.Shape.copy()
    forma.Placement = obj.getGlobalPlacement() * obj.Placement.inverse() * forma.Placement
    return forma


def comprobar_cuerpos(formas):
    invalidos = []
    solidos = []
    for codigo, forma in formas.items():
        cuerpos = forma.Solids
        if not cuerpos or not forma.isValid() or len(forma.Faces) != sum(len(s.Faces) for s in cuerpos):
            invalidos.append(codigo)
        for i, s in enumerate(cuerpos, 1):
            if not s.isValid() or not s.isClosed() or s.Volume <= 0:
                invalidos.append(f"{codigo}/{i}")
            solidos.append((f"{codigo}/{i}", s))
    if invalidos:
        raise ValueError(f"Geometría inválida o caras libres: {invalidos}")
    return solidos


def solapes(solidos):
    cajas = [(id_, forma, forma.BoundBox) for id_, forma in solidos]
    cajas.sort(key=lambda x: x[2].XMin)
    verificados = 0
    fallos = []
    for i, (id_a, a, x) in enumerate(cajas):
        for id_b, b, y in cajas[i+1:]:
            if x.XMax - y.XMin <= TOL_EJE_MM:
                break
            if (min(x.XMax, y.XMax)-max(x.XMin, y.XMin) <= TOL_EJE_MM
                or min(x.YMax, y.YMax)-max(x.YMin, y.YMin) <= TOL_EJE_MM
                or min(x.ZMax, y.ZMax)-max(x.ZMin, y.ZMin) <= TOL_EJE_MM):
                continue
            verificados += 1
            v = a.common(b).Volume
            if v > TOL_VOLUMEN_MM3:
                fallos.append(dict(a=id_a, b=id_b, volumen_mm3=v))
    return verificados, fallos


def validar_bop(formas, codigos):
    for codigo in codigos:
        for solido in formas[codigo].Solids:
            solido.check(True)


def nombres_step(codigo, cantidad):
    if cantidad == 1:
        return [codigo]
    return [f"{codigo}_S{i:02d}" for i in range(1,cantidad+1)]


def corregir_camara(doc):
    """Particiona el volumen común de dos sólidos del STEP comercial EQ111."""
    objeto = doc.EQ111
    original = objeto.Shape
    solidos = list(original.Solids)
    if len(solidos) != 13:
        raise ValueError("La cámara debe corresponder al STEP OEM de 13 sólidos auditado.")
    cuerpo, vecino = solidos[5:7]
    volumen = cuerpo.common(vecino).Volume
    if abs(volumen-34.9380551) > .01:
        raise ValueError(f"El solape interno de la cámara cambió: {volumen:g} mm³.")
    resto = cuerpo.cut(vecino).removeSplitter()
    if len(resto.Solids) != 1 or not resto.isValid() or resto.common(vecino).Volume > TOL_VOLUMEN_MM3:
        raise ValueError("La corrección de la cámara perdió la topología prevista.")
    resto.check(True)
    vecino.check(True)
    solidos[5] = resto
    final = Part.makeCompound(solidos)
    variacion = sum(s.Volume for s in original.Solids)-sum(s.Volume for s in final.Solids)
    if len(final.Solids)!=len(solidos) or abs(variacion-volumen)>1e-5:
        raise ValueError("La partición de la cámara modificó más volumen que la intersección.")
    extremos = ("XMin", "YMin", "ZMin", "XMax", "YMax", "ZMax")
    cambio = max(abs(getattr(original.BoundBox,k)-getattr(final.BoundBox,k)) for k in extremos)
    if cambio>TOL_EJE_MM:
        raise ValueError(f"La cámara corrigió su envolvente en {cambio:g} mm.")
    objeto.Shape = final
    doc.recompute()
    return dict(id="EQ111", cuerpo_recortado=6, cuerpo_referencia=7, volumen_retirado_mm3=volumen,
                cambio_envolvente_mm=cambio, solidos=len(solidos), masa_nominal_kg=float(objeto.MasaNominalKg))


def exportar(doc, formas, bom, ruta):
    auxiliar = app.newDocument("IntercambioSimSolid")
    try:
        raiz = auxiliar.addObject("App::Part", "AETHER_R07")
        raiz.Label = "AETHER R07 - mesa rigida, 86.021 ms"
        grupos = {}
        for fila in bom:
            id_ = fila["id"]
            nombre_grupo = fila["grupo"]
            if nombre_grupo not in grupos:
                grupo = auxiliar.addObject("App::Part", nombre_grupo)
                grupo.Label = nombre_grupo
                raiz.addObject(grupo)
                grupos[nombre_grupo] = grupo
            contenedor = grupos[nombre_grupo]
            cuerpos = formas[id_].Solids
            if len(cuerpos)>1:
                sub = auxiliar.addObject("App::Part", id_)
                sub.Label = id_
                contenedor.addObject(sub)
                contenedor=sub
            color = doc.getObject(id_).ColorCAD
            for nombre, cuerpo in zip(nombres_step(id_,len(cuerpos)),cuerpos):
                objeto = auxiliar.addObject("Part::Feature", nombre)
                objeto.Label = nombre
                contenedor.addObject(objeto)
                objeto.Shape = cuerpo
                if objeto.ViewObject is not None:
                    objeto.ViewObject.ShapeColor = color
        auxiliar.recompute()
        Import.export([raiz], str(ruta))
    finally:
        app.closeDocument(auxiliar.Name)


def reimportar(ruta, formas):
    doc = app.newDocument("CotejoSTEP")
    try:
        Import.insert(str(ruta), doc.Name)
        ids = {k:nombres_step(k,len(forma.Solids)) for k,forma in formas.items()}
        esperados = {nombre for nombres in ids.values() for nombre in nombres}
        lista = [(obj.Label, mundial(obj)) for obj in doc.Objects
                 if obj.isDerivedFrom("Part::Feature") and obj.Label in esperados]
        piezas = dict(lista)
        if len(lista) != len(piezas) or piezas.keys() != esperados:
            raise ValueError(f"El STEP cambió los identificadores: {sorted(esperados-piezas.keys())[:15]}")
        copia={k:piezas[n[0]] if len(n)==1 else Part.makeCompound([piezas[s] for s in n]) for k,n in ids.items()}
        cuerpos = comprobar_cuerpos(copia)
        errores_v, errores_c, errores_caja = [], [], []
        for codigo, original in formas.items():
            final = copia[codigo]
            if len(original.Solids) != len(final.Solids):
                raise ValueError(f"Cambió la cantidad de sólidos de {codigo}.")
            extremos = ("XMin", "YMin", "ZMin", "XMax", "YMax", "ZMax")
            errores_caja.append(max(abs(getattr(original.BoundBox,k)-getattr(final.BoundBox,k)) for k in extremos))
            candidatos=list(final.Solids)
            for solido in original.Solids:
                centro=solido.CenterOfMass
                i=min(range(len(candidatos)), key=lambda k:(candidatos[k].CenterOfMass-centro).Length)
                concordante=candidatos.pop(i)
                errores_c.append((concordante.CenterOfMass-centro).Length)
                errores_v.append(abs(solido.Volume-concordante.Volume))
        if max(errores_caja)>.025 or max(errores_v)>1. or max(errores_c)>.025:
            raise ValueError(f"La traducción STEP cambió volumen o posición: {max(errores_v)}, {max(errores_c)}.")
        print(f"STEP reimportado: {len(copia)} posiciones y {len(cuerpos)} sólidos.", flush=True)
        pares, cruces = solapes(cuerpos)
        if cruces:
            raise ValueError(f"Interferencias tras el intercambio STEP: {cruces}")
        return dict(posiciones=len(copia), solidos=len(cuerpos), pares_evaluados=pares,
                    solapes=cruces, max_error_volumen_mm3=max(errores_v),
                    max_error_centro_mm=max(errores_c), max_error_limite_mm=max(errores_caja))
    finally:
        app.closeDocument(doc.Name)


def escribir_componentes(ruta, bom, formas):
    columnas = [*bom[0], "solidos_STEP", "volumen_STEP_mm3", "identificadores_STEP"]
    with ruta.open("w", newline="", encoding="utf-8-sig") as f:
        w=csv.DictWriter(f, fieldnames=columnas)
        w.writeheader()
        for fila in bom:
            forma=formas[fila["id"]]
            volumen=sum(s.Volume for s in forma.Solids)
            n=len(forma.Solids)
            w.writerow({**fila, "solidos_STEP":n, "volumen_STEP_mm3":f"{volumen:.8f}",
                        "identificadores_STEP":";".join(nombres_step(fila["id"],n))})


def referencia_cargas(destino, caso, traza):
    with traza.open(newline="", encoding="utf-8") as f:
        muestra=min(csv.DictReader(f),key=lambda fila:abs(float(fila["t_s"])-caso["t_s"]))
    if abs(float(muestra["t_s"])-caso["t_s"])>1e-9:
        raise ValueError("La traza no contiene el instante crítico.")
    campos=("normal_mesa_I_N", "normal_mesa_D_N", "normal_mesa_carga_N")
    archivo=destino/"traza_simscape_impacto_r07.csv"
    copy2(traza,archivo)
    escribir_json(destino/"caso_critico_r07.json",{
        "ensayo":caso["caso"], "t_s":caso["t_s"], "q_deg":caso["q_deg"],
        "masa_total_cad_kg":caso["masa_kg"], "masa_portacarga_kg":2.,
        "ejes":{"x":"avance", "y":"izquierda", "z":"vertical ascendente"},
        "gravedad_m_s2":[0,0,-9.80665], "definicion":"Instantánea geométrica del pico de fuerza medido en J6",
        "torsor_J6":{"destino":"AR23 en el modelo proximal condensado", **caso["cargas"]["Brida"]},
        "normales_mesa_N":{k:float(muestra[k]) for k in campos}, "archivo_traza":archivo.name,
        "sha256_traza_impacto":caso["sha256_carga"],
    })


def preparar(fuente, destino):
    original = fuente/"AETHER-R07.FCStd"
    libro = fuente/"bom_r07.csv"
    verificacion = leer_json(fuente/"verificacion_r07.json")
    resumen = leer_json(fuente/"volumen3d/revision/ensamble/resumen.json")
    caso=resumen["casos"]["j6"]
    identificacion = huella(original)
    if identificacion != verificacion["sha256_cad"] or identificacion != resumen["sha256_cad"]:
        raise ValueError("El CAD y los resultados estructurales deben pertenecer a la misma revisión.")
    traza=fuente/"simulaciones_criticas/impacto"/f"impacto_{caso['caso']}_r07.csv"
    if huella(traza) != caso["sha256_carga"]:
        raise ValueError("La traza de J6 tiene otra huella.")
    with libro.open(newline="", encoding="utf-8") as f:
        bom=list(csv.DictReader(f))
    destino.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".exportacion-",dir=destino.parent) as temporal:
        carpeta=Path(temporal)
        inicio=monotonic()
        doc=app.openDocument(str(original))
        try:
            error_pose=colocar_postura(doc,caso)
            correccion=corregir_camara(doc)
            formas={fila["id"]:mundial(doc.getObject(fila["id"])) for fila in bom}
            cuerpos=comprobar_cuerpos(formas)
            criticos=("CH01","CH03D","CH03I","CH11","SU04","AR20","AR22","AR23","PI01","PI09","AB5CI","AB5CE")
            validar_bop(formas,criticos)
            pares, cruces = solapes(cuerpos)
            if cruces:
                raise ValueError(f"El CAD en la postura de análisis contiene interferencias: {cruces}")
            print(f"Origen: {len(formas)} posiciones, {len(cuerpos)} sólidos y {pares} pares revisados.",flush=True)
            ruta=carpeta/f"{NOMBRE}.step"
            exportar(doc,formas,bom,ruta)
            with ruta.open("rb") as f:
                cabecera=f.read(1024)
            if b"AUTOMOTIVE_DESIGN" not in cabecera:
                raise ValueError("El destino requiere la exportación STEP AP214.")
            print(f"Exportado STEP AP214: {ruta.stat().st_size:,} bytes.",flush=True)
            cotejo=reimportar(ruta,formas)
            escribir_componentes(carpeta/"componentes_r07.csv",bom,formas)
            referencia_cargas(carpeta,caso,traza)
            nativo=carpeta/f"{NOMBRE}.FCStd"
            doc.saveAs(str(nativo))
            if huella(original)!=identificacion:
                raise ValueError("El CAD maestro cambió durante la exportación.")
        finally:
            app.closeDocument(doc.Name)
        escribir_json(carpeta/"verificacion_geometrica.json",dict(
            esquema="STEP AP214", t_s=caso["t_s"], q_deg=caso["q_deg"],
            sha256_cad_maestro=identificacion, sha256_bom=huella(libro),
            sha256_step=huella(ruta), sha256_fcstd_copia=huella(nativo), error_TCP_mm=error_pose,
            fuente=dict(posiciones=len(formas),solidos=len(cuerpos),pares_evaluados=pares,solapes=cruces),
            paso_reimportado=cotejo, BOP_local=list(criticos),
            correcciones=[correccion],
            umbral_solape_mm3=TOL_VOLUMEN_MM3,tolerancia_cajas_mm=TOL_EJE_MM,
            tiempo_s=monotonic()-inicio))
        destino.mkdir(exist_ok=False)
        for archivo in carpeta.iterdir():
            archivo.replace(destino/archivo.name)


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--fuente",type=Path,default=RAIZ/"build/retencion_r07")
    p.add_argument("--destino",type=Path,default=RAIZ/"mechanical system/simsolid/r07")
    a=p.parse_args()
    if a.destino.exists():
        p.error("indica un destino nuevo para conservar la entrega anterior")
    preparar(a.fuente.resolve(),a.destino.resolve())
