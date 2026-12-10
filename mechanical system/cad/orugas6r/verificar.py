"""Comprobación de la revisión nativa, holguras, extracción y barrido sobre las mesas."""

import argparse
import csv
from hashlib import sha256
from itertools import combinations, pairwise
from math import cos, degrees, hypot, sin
from pathlib import Path

from conjunto import app, V, Y, Part, ROOT, CONFIG, G, REV, RECTOS, caja, cilindro, construir, pivotes_oruga, guardar_json, vector
from geometria import postura_mesa, postura_preparacion

TOL=1e-5
UMBRAL=0.06


def limites(s):
    b=s.BoundBox
    return (b.XMin,b.YMin,b.ZMin,b.XMax,b.YMax,b.ZMax)


def cerca(a,b):
    return all(min(a[i+3],b[i+3])-max(a[i],b[i])>TOL for i in range(3))


def interferencias(formas, pares):
    boxes={k:limites(s) for k,s in formas.items()}
    resultado=[]
    for a,b in pares:
        if cerca(boxes[a],boxes[b]):
            v=abs(formas[a].common(formas[b]).Volume)
            if v>UMBRAL:
                resultado.append([a,b,v])
    return resultado


def contener(formas,m):
    salidas=[]
    for r in m.reservas:
        b=limites(caja(r["origen_mm"],r["dimensiones_mm"]))
        inv=m.grupos[r["marco"]].getGlobalPlacement().inverse()
        identificados=[k for k in formas for codigo in r["contenido"].split() if k.startswith(codigo)]
        for codigo in identificados:
            local=formas[codigo].copy()
            local.Placement=inv*local.Placement
            v=limites(local)
            if not all(b[i]-TOL<=v[i] and b[i+3]+TOL>=v[i+3] for i in range(3)):
                salidas.append([r["id"],codigo])
    return salidas


def extraccion_recta(formas,objetos,desplazamiento,retirar,ejes_redondos=()):
    """Prueba el prisma barrido de cada volumen de equipo en el sentido de retirada."""
    obstaculos={k:limites(f) for k,f in formas.items() if k not in set(objetos)|set(retirar)}
    choques=set()
    for codigo in objetos:
        v=limites(formas[codigo])
        delta=vector(desplazamiento)
        final=tuple(v[i]+delta[i%3] for i in range(6))
        swept=tuple(min(v[i],final[i]) if i<3 else max(v[i],final[i]) for i in range(6))
        if codigo in ejes_redondos and delta[0]==delta[2]==0:
            barrido=cilindro(((v[0]+v[3])/2,swept[1],(v[2]+v[5])/2),
                             (v[3]-v[0])/2,swept[4]-swept[1],Y)
        else:
            barrido=caja(swept[:3],tuple(swept[i+3]-swept[i] for i in range(3)))
        for otro,box in obstaculos.items():
            if cerca(swept,box) and abs(barrido.common(formas[otro]).Volume)>UMBRAL:
                choques.add(otro)
    return sorted(choques)


def mesas_en_base():
    import json
    recinto=json.loads((ROOT/"escenarios/recinto.json").read_text())
    salida={}
    for id in ("recogida","entrega"):
        est=recinto["estaciones"][id]
        x,y,q=est["pose_xy_yaw"]
        ajuste=(700-CONFIG.get("alcance_mesa_mm",700))/1000
        x,y=x+ajuste*cos(q),y+ajuste*sin(q)
        cub=recinto["cajas"][est["equipo"]]
        a,b,c,d=[1000*v for v in cub["xmin_ymin_xmax_ymax_m"]]
        mesa=caja((a,b,0),(c-a,d-b,1000*cub["altura_m"]))
        marco=app.Placement(V(1000*x,1000*y,0),app.Rotation(V(0,0,1),degrees(q)))
        mesa.Placement=marco.inverse()*mesa.Placement
        salida[id]=mesa
    return salida


def verificar(salida,barrido=None,constructor=construir):
    modelo,_=constructor()
    revision=modelo.revision
    serie=revision[-3:]
    articulaciones=("Giro","Hombro","Codo","Rollo","Inclinacion","Brida")
    propiedades=salida/f"propiedades_{serie.lower()}.json"
    nativo=salida/f"AETHER-{serie}.FCStd"
    fuente=app.openDocument(str(nativo))
    assert sum("Codigo" in o.PropertiesList for o in fuente.Objects)==len(modelo.items)
    volumenes_nativos=sorted(s.Volume for o in fuente.Objects if "Codigo" in o.PropertiesList for s in o.Shape.Solids)
    pose=fuente.Carga.getGlobalPlacement()
    for alias in tuple(modelo.celdas)[:6]:
        celda=modelo.celdas[alias]
        valor=fuente.Parametros.getContents(celda)
        fuente.Parametros.set(celda,str(float(valor)+4))
        fuente.recompute()
        nuevo=fuente.Carga.getGlobalPlacement()
        assert (pose.Base-nuevo.Base).Length>TOL or pose.Rotation.isSame(nuevo.Rotation,1e-9) is False
        fuente.Parametros.set(celda,valor)
        fuente.recompute()
    app.closeDocument(fuente.Name)
    formas=modelo.formas()
    scan=interferencias(formas,combinations(formas,2))
    sin_reserva=contener(formas,modelo)
    archivo=salida/f"AETHER-{serie}-estiba.step"
    paso=Part.read(str(archivo))
    volumenes_step=sorted(s.Volume for s in paso.Solids)
    volumen_referencia=sum(volumenes_nativos)
    vol=abs(sum(volumenes_step)-volumen_referencia)
    # El STEP R06 incluye las superficies curvas originales del conjunto óptico.
    # Se conserva el conteo exacto y se coteja el volumen total a cinco ppm.
    error_relativo_step=5e-6 if serie in ("R06","R07") else 1e-6
    limite_step=1.0 if serie=="R02" else max(1.0,error_relativo_step*volumen_referencia)
    solidos_nativos=len(volumenes_nativos)
    assert len(volumenes_step)==solidos_nativos and vol<limite_step, (vol,len(volumenes_step),solidos_nativos)
    assert max(abs(a-b) for a,b in zip(volumenes_nativos,volumenes_step))<1.0, "Volumen por pieza distinto en el STEP."

    puntos=pivotes_oruga()
    err=max(abs((a-b).Length-G["paso_eslabon"]) for a,b in pairwise([*puntos,puntos[0]]))
    piezas_suelo=[k for k in formas if k.startswith("PA") and abs(limites(formas[k])[2])<TOL]
    assert len(piezas_suelo)==2*RECTOS and err<1e-10
    maximo=max(hypot(x,y) for a,b,c,d,e,f in map(limites,formas.values()) for x in (a,d) for y in (b,e))
    min_z=min(limites(f)[2] for f in formas.values())
    frente=["CH06","CH131","CH132"]
    if serie in ("R05","R06","R07"):
        bandeja=[k for k in formas if k.startswith(("NV","EQ10","EQ11"))]
        piezas_apoyo=[k for k in formas if k.startswith("ET")]
        frente.extend([*bandeja,*piezas_apoyo])
    acceso = {
       "bateria":extraccion_recta(formas,["EQ01"],V(-155,0,0),["CH08","CH091","CH092"]),
       "potencia":extraccion_recta(formas,["EQ02","EQ03","EQ04","BT03","BT04","BS041","BS042"],
                                  V(0,0,240),["TA01","EQ13","EQ14"]),
       "control":extraccion_recta(formas,["EQ05","EQ06","BT05","BT06","BS061","BS062"],
                                  V(0,0,230),["TA01","EQ13","EQ14"]),
       "frente_positivo":extraccion_recta(formas,["EQ07","EQ08"],V(104,0,0),frente),
       "escintilador":extraccion_recta(formas,["EQ09"],V(104,0,0),frente)
    }
    if serie in ("R05","R06","R07"):
        acceso["bandeja_percepcion"]=extraccion_recta(
            formas,bandeja,V(95,0,0),["CH06"])
    for lado,signo in (("I",1),("D",-1)):
        motor="TG01"+lado
        conector="TG16"+lado
        desmontables=[f.objeto.Name for f in modelo.items if f.grupo=="Oruga"+lado]
        acceso["motor_"+lado]=extraccion_recta(formas,[motor,conector],V(0,signo*159,0),
                                     [*desmontables,"CH03T"+lado],ejes_redondos=(motor,) if serie in ("R03","R04","R05","R06","R07") else ())
    r={"revision":revision,"partes":len(formas),"sha256_cad":sha256(nativo.read_bytes()).hexdigest(),
       "sha256_propiedades":sha256(propiedades.read_bytes()).hexdigest(),
       "step_solidos":len(paso.Solids),"error_volumen_step_mm3":vol,"error_volumen_step_relativo":vol/volumen_referencia,
       "estiba_radio_conservador_mm":maximo,"estiba_interferencias":scan,
       "motores_y_equipos_fuera_de_reserva":sin_reserva,"extraccion_rectilinea":acceso,
       "desviacion_paso_mm":err,"zapatas_apoyadas":len(piezas_suelo),
       "minima_altura_mm":min_z,"posturas":{}}
    if serie in ("R06","R07"):
        r["estiba_extremos_x_mm"]=[min(f.BoundBox.XMin for f in formas.values()),
                                    max(f.BoundBox.XMax for f in formas.values())]
    mesas = mesas_en_base()
    for z in (780,865):
        q=postura_mesa(z)
        modelo.postura(q)
        f=modelo.formas()
        pares = [(a,b) for a,b in combinations(f,2)
                 if a.startswith(("AR","AB","JG","PI","R7","CA03","CA04","Pieza")) or b.startswith(("AR","AB","JG","PI","R7","CA03","CA04","Pieza"))]
        cruces=interferencias(f,pares)
        tcp = vector(modelo.doc.Carga.getGlobalPlacement().Base)
        assert (V(*tcp)-V(CONFIG.get("alcance_mesa_mm",700),0,z)).Length<TOL
        if z==780:
            modelo.postura(q,130)
            abierto=modelo.formas()
            mordazas=("PI071","PI072") if serie=="R07" else ("PI081","PI082")
            r["holgura_apertura_mm"]=min(abierto[k].distToShape(abierto["Pieza"])[0] for k in mordazas)
            r["margen_dedos_mesa_mm"]=min(limites(f[k])[2]-limites(f["Pieza"])[2] for k in ("PI071","PI072"))
        r["posturas"][str(z)]={"angulo_deg":q,"tcp_mm":tcp,"interferencias":cruces}
    if serie in ("R05","R06","R07"):
        apoyos=[]
        pares_apoyo=[(a,b) for a,b in combinations(formas,2) if a.startswith("ET") or b.startswith("ET")]
        modelo.postura(CONFIG["estiba_deg"])
        for fraccion in (0.,.25,.5,.75,1.):
            modelo.hoja.set(modelo.celdas["ApoyosDesplegados"],str(fraccion))
            modelo.hoja.set(modelo.celdas["PasadorApoyoInsertado"],str(int(fraccion==1)))
            modelo.doc.recompute()
            estado=modelo.formas()
            apoyos.append({"fraccion_despliegue":fraccion,
                           "altura_zapatas_mm":[limites(estado[f"ET{l}P"])[2] for l in "ID"],
                           "interferencias":interferencias(estado,pares_apoyo)})
        r["estabilizadores"]=apoyos
        assert all(min(e["altura_zapatas_mm"])>=-TOL for e in apoyos)
        assert max(abs(z) for z in apoyos[-1]["altura_zapatas_mm"])<=TOL
        acceso["apoyos_abatibles_desplegados"]=extraccion_recta(
            estado,piezas_apoyo,V(95,0,0),["CH06",*bandeja])
    if barrido:
        grupos={fila.objeto.Name:fila.grupo for fila in modelo.items}
        moviles={*articulaciones,"Carga","Dedo1","Dedo2"}
        base=interferencias(formas,((a,b) for a,b in combinations(formas,2) if
                                  grupos[a] not in moviles and grupos[b] not in moviles))
        assert not base
        pares=[(a,b) for a,b in combinations(formas,2) if grupos[a]!=grupos[b] and
                                   (grupos[a] in moviles or grupos[b] in moviles)]
        resultados={k:[] for k in mesas}
        with barrido.open(newline="",encoding="utf-8") as datos:
            for i,fila in enumerate(csv.DictReader(datos),1):
                q=[degrees(float(fila[f"q{j}_rad"])) for j in range(1,7)]
                modelo.postura(q)
                f={**formas, **modelo.formas(lambda fila:fila.grupo in moviles)}
                choques=interferencias(f,pares)
                for k,tablero in mesas.items():
                    f["Mesa"]=tablero
                    externos=interferencias(f,((a,"Mesa") for a in formas if grupos[a] in moviles))
                    if choques or externos:
                        resultados[k].append([i,choques+externos])
                objetivo=V(*(1000*float(fila[f"tcp_{e}_m"]) for e in "xyz"))
                assert (modelo.doc.Carga.getGlobalPlacement().Base-objetivo).Length<0.001
        r["barrido"]={k:{"muestras":i,"interferencias":v} for k,v in resultados.items()}
    guardar_json(salida/f"verificacion_{serie.lower()}.json",r)
    problemas=[scan,sin_reserva,[v for v in acceso.values() if v],
               [x for x in r["posturas"].values() if x["interferencias"]],
               [x for x in r.get("barrido",{}).values() if x["interferencias"]],
               [x for x in r.get("estabilizadores",[]) if x["interferencias"]]]
    print("Problemas geométricos:",[len(g) for g in problemas],[g[:6] for g in problemas],flush=True)
    assert not any(problemas) and maximo<=CONFIG.get("radio_estiba_max_mm",300) and min_z>-TOL


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--salida",type=Path,default=ROOT/"build/redisenio")
    p.add_argument("--barrido",type=Path)
    args=p.parse_args()
    verificar(args.salida.resolve(),args.barrido)
