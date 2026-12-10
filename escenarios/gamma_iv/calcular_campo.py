"""Transporte fotónico de la celda IV con portafuente elevado o sumergido."""
import argparse
import hashlib
import json
import os
import sys
from pathlib import Path

import numpy as np
import openmc
from cerramiento import cerramiento

DIRECTORIO=Path(os.environ.get("AETHER_ESCENARIO_GAMMA",Path(__file__).resolve().parent)).resolve()
CONFIG=json.loads((DIRECTORIO/"configuracion.json").read_text())
RECINTO=json.loads((DIRECTORIO/"recinto.json").read_text())
SRC=CONFIG["fuente_virtual"]


def mat(name,dens,parts):
    material=openmc.Material(name=name)
    material.set_density("g/cm3",dens)
    for elem,wo in parts.items():
        material.add_element(elem,wo,"wo")
    return material


def region(x0,y0,x1,y1,z0,z1,**kwargs):
    return -openmc.model.RectangularParallelepiped(*(100*np.array([x0,x1,y0,y1,z0,z1])),**kwargs)


def ejecutar(destino,biblioteca,npart,lotes,piloto,estado):
    destino.mkdir(exist_ok=True,parents=True)
    w,h=RECINTO["limites_m"]
    z=RECINTO["altura_m"]
    e=RECINTO["envolvente_m"]
    cubierta=RECINTO.get("espesor_cubierta_m",e)
    muros=RECINTO.get("espesor_muros_m",{})
    x0=-muros.get("oeste",e)
    y0=-muros.get("sur",e)
    x1=w+muros.get("este",e)
    y1=h+muros.get("norte",e)
    air=mat("Aire seco",.001205,{"C":.000124,"N":.755268,"O":.231781,"Ar":.012827})
    conc=mat("Concreto ordinario",2.3,{"H":.02210,"C":.002484,"O":.57493,"Na":.015208,"Mg":.001266,
                                    "Al":.019953,"Si":.304627,"K":.010045,"Ca":.042951,"Fe":.006435})
    steel=mat("Acero equivalente de armarios",.785,{"Fe":1.})
    al=mat("Aluminio",2.7,{"Al":1.})
    fills={"concreto":conc,"acero_efectivo":steel,"aluminio":al}
    agua=mat("Agua de piscina",.997,{"H":.111894,"O":.888106})
    materials=openmc.Materials([air,conc,steel,al,agua])
    if any(c["material"]=="tote_equivalente" for c in RECINTO["cajas"].values()):
        tote=mat("Tote de aluminio homogeneizado",.145,{"Al":1.})
        fills["tote_equivalente"]=tote
        materials.append(tote)
    if any(c["material"]=="fibra_equivalente" for c in RECINTO["cajas"].values()):
        fibra=mat("Contenedor de fibra homogeneizado",.16,{"C":.35,"H":.05,"O":.39,"Si":.21})
        fills["fibra_equivalente"]=fibra
        materials.append(fibra)
    materials.cross_sections=str(biblioteca)
    inner=region(0,0,w,h,0,z)
    p=RECINTO["piscina"]
    water=region(*p["huella_m"],p["fondo_m"],p["superficie_m"])
    hueco=region(*p["huella_m"],p["superficie_m"],0) if p["superficie_m"]<0 else None
    boxes=cerramiento(RECINTO)
    xmin=min(lo[0] for _,lo,_ in boxes)
    ymin=min(lo[1] for _,lo,_ in boxes)
    outer=region(xmin-.25,ymin-.25,x1+.25,y1+.25,p["fondo_m"]-e-.25,z+cubierta+.25,boundary_type="vacuum")
    # Bajo la losa solo se idealiza el entorno inmediato de la piscina.
    floor=region(x0,y0,x1,y1,-e,z+cubierta)
    exterior_acero=[]
    if "cubierta_escalonada" in RECINTO:
        floor=inner|region(x0,y0,x1,y1,-e,0)
        for name,lo,hi in boxes:
            solid=region(*lo[:2],*hi[:2],lo[2],hi[2])
            floor |= solid
            if name.startswith("puerta_"):
                exterior_acero.append(solid)
    a0,b0,a1,b1=p["huella_m"]
    pool_block=region(a0-e,b0-e,a1+e,b1+e,p["fondo_m"]-e,0)
    concrete=(floor|pool_block)&~inner&~water
    if hueco is not None:
        concrete &= ~hueco
    for leaf in exterior_acero:
        concrete &= ~leaf
    cells=[
        openmc.Cell(name="Cerramiento y cubeto ideal",fill=conc,region=concrete),
        openmc.Cell(name="Piscina de almacenamiento",fill=agua,region=water),
        openmc.Cell(name="Exterior virtual bajo losa",fill=air,region=outer&~floor&~pool_block)]
    cells.extend(openmc.Cell(name="Hoja exterior",fill=steel,region=leaf) for leaf in exterior_acero)
    if hueco is not None:
        cells.append(openmc.Cell(name="Aire sobre la lámina de agua",fill=air,region=hueco))
    free=inner
    for name,box in RECINTO["cajas"].items():
        if box["material"]=="reserva":
            continue
        r=region(*box["xmin_ymin_xmax_ymax_m"],box.get("zmin_m",0),box["altura_m"])
        if "chaflan_noroeste_m" in box:
            x,_,_,Y=box["xmin_ymin_xmax_ymax_m"]
            r &= +openmc.Plane(a=1,b=-1,c=0,d=100*(x+box["chaflan_noroeste_m"]-Y))
        cells.append(openmc.Cell(name=name,fill=fills[box["material"]],region=r))
        free &= ~r
    cells.append(openmc.Cell(name="Aire",fill=air,region=free))
    cfg=openmc.Settings()
    cfg.run_mode="fixed source"
    cfg.photon_transport=True
    cfg.survival_biasing=True
    cfg.seed=481093 if estado=="elevado" else 481094
    if RECINTO["revision"]=="M06":
        cfg.seed+=4
    elif RECINTO["revision"] in ("M07","M08","M09","M10","M11","M12"):
        cfg.seed={"elevado":481101,"atascado":481102,"sumergido":481103}[estado]
        cfg.seed+=4*("M07","M08","M09","M10","M11","M12").index(RECINTO["revision"])
    cfg.particles=npart
    cfg.batches=lotes
    cfg.statepoint={"batches":[lotes]}
    cfg.output={"summary":False,"tallies":False}
    rack=RECINTO["portafuente"]
    center=100*np.asarray(rack[f"{estado}_m"])
    extent=50*np.asarray(rack["dimensiones_m"])
    cfg.source=openmc.IndependentSource(
        space=openmc.stats.Box(center-extent,center+extent),
        angle=openmc.stats.Isotropic(),
        energy=openmc.stats.Discrete(SRC["energia_eV"],[.5,.5]),particle="photon")
    m=CONFIG["malla"]
    nx=(18 if piloto else m["nx"])
    ny=(14 if piloto else m["ny"])
    mesh=openmc.RectilinearMesh()
    mesh.x_grid=np.linspace(0,100*w,nx+1)
    mesh.y_grid=np.linspace(0,100*h,ny+1)
    mesh.z_grid=100*np.array(m["z_bordes_m"])
    energy=np.sort(np.r_[np.geomspace(1000,2e6,400),SRC["energia_eV"]])
    enabs=openmc.data.mass_energy_absorption_coefficient("Si")
    filtro=openmc.EnergyFunctionFilter(energy,energy*enabs(energy)*1.602176634e-16)
    tally=openmc.Tally(name="dosis_si")
    tally.filters=[openmc.MeshFilter(mesh),openmc.ParticleFilter(["photon"]),filtro]
    tally.scores=["flux"]
    scores=[tally]
    if estado=="sumergido":
        agua_mesh=openmc.RectilinearMesh()
        agua_mesh.x_grid=np.linspace(100*a0,100*a1,12)
        agua_mesh.y_grid=np.linspace(100*b0,100*b1,8)
        agua_mesh.z_grid=np.linspace(100*p["fondo_m"],100*p["superficie_m"],27)
        underwater=openmc.Tally(name="respuesta_en_piscina")
        underwater.filters=[openmc.MeshFilter(agua_mesh),openmc.ParticleFilter(["photon"]),filtro]
        underwater.scores=["flux"]
        scores.append(underwater)
    model=openmc.Model(openmc.Geometry(cells),materials,cfg,openmc.Tallies(scores))
    sp=model.run(cwd=destino,threads=1,openmc_exec=str(Path(sys.executable).with_name("openmc")))
    nz=len(mesh.z_grid)-1
    vol=(100*w/nx)*(100*h/ny)*np.diff(mesh.z_grid)
    factor=SRC["normalizacion_fotones_s"]*1e6/vol[:,None,None]
    with openmc.StatePoint(sp) as result:
        t=result.get_tally(name="dosis_si")
        dose=t.mean.reshape(nz,ny,nx).transpose(0,2,1)*factor
        dev=t.std_dev.reshape(nz,ny,nx).transpose(0,2,1)*factor
        if estado=="sumergido":
            t2=result.get_tally(name="respuesta_en_piscina")
            mx,my,mz=agua_mesh.dimension
            volume=np.prod([np.diff(k)[0] for k in (agua_mesh.x_grid,agua_mesh.y_grid,agua_mesh.z_grid)])
            f=SRC["normalizacion_fotones_s"]*3600/volume
            rate=t2.mean.reshape(mz,my,mx).transpose(2,1,0)*f
            np.savez_compressed(destino/"piscina_si.npz",tasa_Gy_h=rate,
                                x_m=agua_mesh.x_grid/100,y_m=agua_mesh.y_grid/100,z_m=agua_mesh.z_grid/100)
    np.savez_compressed(destino/"campo_si.npz",tasa_uGy_s=dose,sigma_uGy_s=dev,
                        x_m=mesh.x_grid/100,y_m=mesh.y_grid/100,z_m=mesh.z_grid/100)
    stats={"estado":estado,"version":openmc.__version__,"historias":npart*lotes,"lotes":lotes,"semilla":cfg.seed,
           "malla":[nx,ny,nz],"factor_virtual_fotones_s":SRC["normalizacion_fotones_s"],
           "max_Gy_h":float(dose.max()*3600e-6),"mediana_relativa_pct":float(np.median(dev[dose>0]/dose[dose>0])*100) if (dose>0).any() else None,
           "fraccion_sin_puntaje":float((dose==0).mean()),
           "xml_sha256":hashlib.sha256((destino/"model.xml").read_bytes()).hexdigest(),
           "biblioteca_sha256":hashlib.sha256(biblioteca.read_bytes()).hexdigest()}
    (destino/"campo.json").write_text(json.dumps(stats,indent=2)+"\n")
    print(stats,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("salida",type=Path)
    p.add_argument("--datos",type=Path,required=True)
    p.add_argument("--lotes",type=int,default=30)
    p.add_argument("--particulas",type=int,default=30000)
    p.add_argument("--piloto",action="store_true")
    p.add_argument("--estado",choices=("elevado","atascado","sumergido"),default="elevado")
    a=p.parse_args()
    ejecutar(a.salida.resolve(),a.datos.resolve(),a.particulas,a.lotes,a.piloto,a.estado)
