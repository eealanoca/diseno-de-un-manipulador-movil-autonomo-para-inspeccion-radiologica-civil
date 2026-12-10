"""Convección natural de Boussinesq en el volumen de aire que queda cerrado."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import re

import numpy as np
from scipy.interpolate import RegularGridInterpolator

from leer_foam import lista, patch, parse

from caso_foam import CONFIG, CP, NU, PR, RHO, put

# Carcasa R07 E02 interior y envolventes dominantes, en coordenadas CAD, mm.
BOX = ((-190,-134,38),(170,134,208))
OBSTACULOS = (
    ((-168,-56,55),(-38,56,128)),       # Bandeja y cubierta de batería
    ((92,56,57),(158,112,118)),        # Soportes y drivers de estribor
    ((92,-112,57),(158,-56,128)),      # Soportes y electrónica de babor
    ((-99,-49,160),(21,49,177.5)),     # Relé y bastidor superior
)


def malla(p, h):
    cuts=[sorted({BOX[0][i],BOX[1][i],*(o[j][i] for o in OBSTACULOS for j in (0,1))})
          for i in range(3)]
    vertices=[]
    ids={}
    for ix,x in enumerate(cuts[0]):
        for iy,y in enumerate(cuts[1]):
            for iz,z in enumerate(cuts[2]):
                ids[ix,iy,iz]=len(vertices)
                vertices.append(f"({x} {y} {z})")
    faces=defaultdict(list)
    blocks=[]
    cells=0
    for i in range(len(cuts[0])-1):
        for j in range(len(cuts[1])-1):
            for k in range(len(cuts[2])-1):
                low=[x[t] for x,t in zip(cuts,(i,j,k))]
                high=[x[t+1] for x,t in zip(cuts,(i,j,k))]
                if any(all(a<=u and v<=b for a,b,u,v in zip(A,B,low,high)) for A,B in OBSTACULOS):
                    continue
                v=[ids[i+a,j+b,k+c] for a,b,c in
                   ((0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1))]
                nx,ny,nz=(max(2,round((b-a)/h)) for a,b in zip(low,high))
                cells+=nx*ny*nz
                blocks.append(f"hex ({' '.join(map(str,v))}) ({nx} {ny} {nz}) simpleGrading (1 1 1)")
                for n,ix in enumerate(((0,4,7,3),(1,2,6,5),(0,1,5,4),(3,7,6,2),(0,3,2,1),(4,5,6,7))):
                    id_face=tuple(v[a] for a in ix)
                    d=n//2
                    matches=(high[d]==BOX[1][d]) if n%2 else (low[d]==BOX[0][d])
                    tag="front" if matches and n==1 else "shell" if matches else "equipment"
                    faces[frozenset(id_face)].append((tag,id_face))
    patches={name:[] for name in ("front","shell","equipment")}
    for items in faces.values():
        if len(items)==1:
            a,ids_=items[0]
            patches[a].append("("+" ".join(map(str,ids_))+")")
        else:
            assert len(items)==2
    desc="".join(f"{key} {{type wall; faces ({' '.join(v)});}}\n" for key,v in patches.items())
    put(p,"system/blockMeshDict","convertToMeters 0.001;\nvertices (\n"+"\n".join(vertices)
        +");\nblocks (\n"+"\n".join(blocks)+");\nedges ();\nboundary (\n"+desc+");\nmergePatchPairs ();")
    return cells


def entradas(p,t_panel,loads,iterations):
    def field(name,dim,init,front,shell=None,equip=None,vector=False):
        put(p,"0/"+name,f"""dimensions {dim};
internalField uniform {init};
boundaryField
{{
front {{{front}}}
shell {{{shell or front}}}
equipment {{{equip or front}}}
}}""","volVectorField" if vector else "volScalarField")

    ta=CONFIG["ensayo"]["temperatura_ambiente_C"]+273.15
    field("p","[pressure]",str(CONFIG["ensayo"]["presion_ambiente_Pa"]),
          "type calculated; value $internalField;")
    field("p_rgh","[pressure]","0","type fixedFluxPressure; value uniform 0;")
    field("U","[velocity]","(0 0 0)","type noSlip;",vector=True)
    field("T","[temperature]",str(ta+8),f"type fixedValue; value uniform {t_panel+273.15:.7g};",
          f"type externalTemperature; Ta constant {ta}; h uniform 6; value uniform {ta};",
          "type zeroGradient;")
    put(p,"constant/g","dimensions [acceleration]; value (0 0 -9.80665);","uniformDimensionedVectorField")
    put(p,"constant/physicalProperties",f"""thermoType
{{
 type heRhoThermo; mixture pureMixture; transport const;
 thermo hConst; equationOfState Boussinesq; specie specie; energy sensibleEnthalpy;
}}
mixture
{{
 specie {{molWeight 28.96;}}
 equationOfState {{rho0 {RHO}; T0 {ta}; beta {1/ta:.12g};}}
 thermodynamics {{Cp {CP}; hf 0;}}
 transport {{mu {RHO*NU:.10g}; Pr {PR};}}
}}""")
    put(p,"constant/momentumTransport","simulationType laminar;")
    put(p,"constant/thermophysicalTransport","laminar {model Fourier;}")
    put(p,"constant/fvModels",f"auxiliares {{type heatSource; cellZone all; Q {loads};}}")
    put(p,"system/controlDict",f"""application foamRun;
solver fluid; startFrom startTime; startTime 0; stopAt endTime; endTime {iterations}; deltaT 1;
writeControl timeStep; writeInterval {iterations//4}; purgeWrite 2;
writeFormat ascii; writePrecision 10; writeCompression off;
runTimeModifiable false;
functions
{{
 centros {{type writeCellCentres; libs ("libfieldFunctionObjects.so"); executeControl none; writeControl writeTime;}}
}}""")
    put(p,"system/fvSchemes","""ddtSchemes {default steadyState;}
gradSchemes {default cellLimited Gauss linear 1;}
divSchemes
{
 default none;
 div(phi,U) bounded Gauss upwind;
 div(phi,h) bounded Gauss upwind;
 div(phi,K) bounded Gauss linear;
 div(((rho*nuEff)*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes {default Gauss linear corrected;}
interpolationSchemes {default linear;}
snGradSchemes {default corrected;}""")
    control="""{pRefCell 0; pRefValue 101325;
    nNonOrthogonalCorrectors 0; nCorrectors 2; momentumPredictor yes;}"""
    put(p,"system/fvSolution","""solvers
{
 p_rgh {solver GAMG; smoother GaussSeidel; tolerance 1e-8; relTol 0.03;}
 p_rghFinal {$p_rgh; relTol 0;}
 "((rho|U|h)(Final)?)" {solver PBiCGStab; preconditioner DILU; tolerance 1e-8; relTol 0.03;}
}
relaxationFactors {fields {p_rgh 0.45;} equations {U 0.45; h 0.75;}}
SIMPLE """+control+"\nPIMPLE "+control)


def geometria_celdas(caso):
    malla = caso/"constant/polyMesh"
    pts = lista(malla/"points")
    faces = np.array([list(map(int, f.split())) for f in
                      re.findall(r"^4\(([^)]+)\)", (malla/"faces").read_text(), re.M)])
    return pts[faces], lista(malla/"owner", int), lista(malla/"neighbour", int)


def aplicar_mapa(caso, ducto):
    from balance_termico import Condicion, termica
    from leer_foam import resumen

    datos, _ = resumen(ducto)
    par = CONFIG["ensayo"]
    sol, (y, z, tm) = termica(Condicion("nominal", par["potencia_salida_W"],
                                       par["rendimiento"], par["perdidas_accesorias_internas_W"]), datos)
    campo = RegularGridInterpolator((z[:,0], y[0,:]), tm.filled(sol["cartucho_C"]),
                                  bounds_error=False, fill_value=None)
    corners, _, _ = geometria_celdas(caso)
    info = patch("front", (caso/"constant/polyMesh/boundary").read_text())
    start = int(re.search(r"startFace\s+(\d+);", info)[1])
    count = int(re.search(r"nFaces\s+(\d+);", info)[1])
    yz = corners[start:start+count].mean(axis=1)[:,[2,1]]
    values = campo(yz) + 273.15
    target = caso/"0/T"
    t = target.read_text()
    block = patch("front", t)
    text_value = "value nonuniform List<scalar> " + str(count) + " (\n"
    text_value += "\n".join(f"{v:.7f}" for v in values) + "\n);"
    target.write_text(t.replace(block, re.sub(r"value uniform [^;]+;", text_value, block)))


def resumen_interior(caso, paso=None):
    if paso is None:
        paso = max(int(p.name) for p in caso.iterdir() if p.is_dir() and p.name.isdigit())
    folder = caso/str(paso)
    corners, owner, nei = geometria_celdas(caso)
    count = int(owner.max())+1
    fields = {k: parse((folder/k).read_text(),"internalField",count) for k in ("C","U","T")}
    fields["T"] = fields["T"] - 273.15
    # Todas las celdas de este dominio son ortoedros.
    lower = np.full((count,3),np.inf)
    upper = np.full((count,3),-np.inf)
    bmin,bmax = corners.min(axis=1),corners.max(axis=1)
    for cells in (owner, nei):
        np.minimum.at(lower,cells,bmin[:len(cells)])
        np.maximum.at(upper,cells,bmax[:len(cells)])
    vol = np.prod(upper-lower,axis=1)
    assert (vol>0).all()
    fphi = (folder/"phi").read_text()
    flux = 0.
    boundary = (caso/"constant/polyMesh/boundary").read_text()
    for key in ("front","shell","equipment"):
        size = int(re.search(r"nFaces\s+(\d+);",patch(key,boundary))[1])
        values = parse(patch(key,fphi),"value",size)
        if values is not None:
            flux += np.sum(np.abs(values))
    t = fields["T"]
    return {"celdas":count,"iteraciones":paso,"volumen_aire_m3":vol.sum(),
            "temperatura_min_C":t.min(),"temperatura_max_C":t.max(),
            "temperatura_media_C":np.average(t,weights=vol),
            "velocidad_pico_m_s":np.linalg.norm(fields["U"],axis=1).max(),
            "flujo_frontera_kg_s":float(flux)}, fields


if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("carpeta",type=Path)
    p.add_argument("--frente",type=float,default=73)
    p.add_argument("--mapa-ducto",type=Path)
    p.add_argument("--otros",type=float,default=8)
    p.add_argument("--h",type=float,default=11)
    p.add_argument("--iter",type=int,default=300)
    a=p.parse_args()
    if a.mapa_ducto:
        aplicar_mapa(a.carpeta,a.mapa_ducto)
        raise SystemExit
    print(malla(a.carpeta,a.h),"celdas previstas en gabinete")
    entradas(a.carpeta,a.frente,a.otros,a.iter)
    (a.carpeta/"entradas_e04.json").write_text(json.dumps(vars(a),indent=2,default=str)+"\n")
