"""Generación de un caso conformal de OpenFOAM a partir de las cotas del conjunto."""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path

CONFIG = json.loads(Path(__file__).with_name("configuracion.json").read_text())
HS, FAN, DUCT = (CONFIG[k] for k in ("hs", "fan", "ducto"))
RHO, NU, CP = 1.127, 1.69e-5, 1007.0  # Aire seco alrededor de 40 °C a 101,325 kPa.
PR, PRT = .71, .85


def put(case, name, body, kind="dictionary"):
    file = case / name
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(f"FoamFile\n{{version 2.0; format ascii; class {kind}; object {file.name};}}\n\n" + body + "\n")


def malla(case, size):
    stations = DUCT["estaciones_mm"]
    span = HS["ancho_mm"] / 2
    thick = HS["espesor_aleta_mm"] / 2
    fins = [(center-thick,center+thick) for center in HS["centros_aleta_mm"]]
    spans = sorted({-span,span, *(edge for pair in fins for edge in pair)})
    height_fin = HS["altura_mm"] - HS["base_mm"]
    normal = [0, height_fin/2, height_fin, DUCT["altura_libre_mm"]]
    opening = DUCT["abertura_entrada_mm"]
    offset = FAN["centro_normal_respecto_base_mm"] - opening/2
    vertices = []
    vmap = {}
    for i, s in enumerate(stations):
        for j, b in enumerate(spans):
            for k, n in enumerate(normal):
                b_coord = b if i else b*opening/(2*span)
                n_coord = n if i else offset+n*opening/normal[-1]
                vmap[i,j,k] = len(vertices)
                vertices.append(f"({s:g} {b_coord:.8f} {n_coord:.8f})")

    faces = defaultdict(list)
    blocks = []
    n_total = 0
    for i, (s0,s1) in enumerate(zip(stations,stations[1:])):
        for j,(b0,b1) in enumerate(zip(spans,spans[1:])):
            fin = any((b0,b1)==pair for pair in fins)
            for k,(n0,n1) in enumerate(zip(normal,normal[1:])):
                if i==2 and fin and k<2:
                    continue
                v = [vmap[i+di,j+dj,k+dk] for di,dj,dk in
                     ((0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1))]
                counts = [max(1,round((b-a)/size)) for a,b in ((s0,s1),(b0,b1),(n0,n1))]
                if k==2:
                    counts[2] = max(2,round(1.8/size))
                counts[1] = max(2, counts[1])
                n_total += math.prod(counts)
                blocks.append(f"hex ({' '.join(map(str,v))}) ({' '.join(map(str,counts))}) simpleGrading (1 1 1)")
                for kf, idx in enumerate(((0,4,7,3),(1,2,6,5),
                                           (0,1,5,4),(3,7,6,2),(0,3,2,1),(4,5,6,7))):
                    face = tuple(v[q] for q in idx)
                    tag = "wall"
                    if kf==0 and i==0:
                        tag = "inlet"
                    elif kf==1 and i==len(stations)-2:
                        tag = "outlet"
                    elif (i==2 and ((kf in (2,3) and k<2) or (kf==4 and k in (0,2)))) or (
                        kf==1 and i==1 and k<2 and fin) or (kf==0 and i==3 and k<2 and fin):
                        tag = "hot"
                    faces[frozenset(face)].append((tag,face))
    patches = {p: [] for p in ("inlet","outlet","wall","hot")}
    for entries in faces.values():
        if len(entries)==1:
            tag, ids = entries[0]
            patches[tag].append("("+" ".join(map(str,ids))+")")
        else:
            assert len(entries)==2
    boundaries = "".join(f"{name} {{type {'wall' if name in ('wall','hot') else 'patch'};"
                         f"faces ({' '.join(group)});}}\n" for name,group in patches.items())
    put(case, "system/blockMeshDict", "convertToMeters 0.001;\nvertices (\n"+"\n".join(vertices)
        + "\n);\nblocks (\n"+"\n".join(blocks)+"\n);\nedges ();\nboundary (\n"+boundaries+");\nmergePatchPairs ();")
    return n_total


def inputs(case, q, niter, turbulence=True):
    def field(name, dims, initial, inlet, outlet, wall, hot=None, vector=False):
        put(case, "0/"+name, f"dimensions {dims};\ninternalField uniform {initial};\nboundaryField\n{{\n"
            f"inlet {{{inlet}}}\noutlet {{{outlet}}}\nwall {{{wall}}}\nhot {{{hot or wall}}}\n}}",
            "volVectorField" if vector else "volScalarField")

    area_in = (DUCT["abertura_entrada_mm"]*.001)**2
    u = q / area_in
    zero, pzero = "type zeroGradient;", "type fixedValue; value uniform 0;"
    field("U","[0 1 -1 0 0 0 0]",f"({u:.8g} 0 0)",
          "type flowRateInletVelocity; volumetricFlowRate constant "+f"{q:.10g}; value uniform ({u:.8g} 0 0);",
          "type pressureInletOutletVelocity; value uniform (0 0 0);", "type noSlip;",vector=True)
    field("p","[0 2 -2 0 0 0 0]","0",zero,pzero,zero)
    field("theta","[0 0 0 0 0 0 0]","0",pzero,"type inletOutlet; inletValue uniform 0; value uniform 0;",
          zero,"type fixedValue; value uniform 1;")
    if turbulence:
        k0 = 1.5*(.05*u)**2
        w0 = math.sqrt(k0)/((.09)**.25*.003)
        field("k","[0 2 -2 0 0 0 0]",f"{k0}",f"type fixedValue; value uniform {k0};",
              "type inletOutlet; inletValue uniform "+f"{k0}; value uniform {k0};",
              "type kqRWallFunction; value uniform 0;")
        field("omega","[0 0 -1 0 0 0 0]",f"{w0}",f"type fixedValue; value uniform {w0};",
              "type inletOutlet; inletValue uniform "+f"{w0}; value uniform {w0};",
              f"type omegaWallFunction; value uniform {w0};")
        field("nut","[0 2 -1 0 0 0 0]","0","type calculated; value uniform 0;",
              "type calculated; value uniform 0;","type nutkWallFunction; value uniform 0;")
    put(case,"constant/physicalProperties",f"viscosityModel constant;\nnu {NU};")
    model = "simulationType RAS;\nRAS { model kOmegaSST; turbulence on; }" if turbulence else "simulationType laminar;"
    put(case,"constant/momentumTransport",model)
    put(case,"system/controlDict",f"""application foamRun;
solver incompressibleFluid;
startFrom startTime; startTime 0; stopAt endTime; endTime {niter}; deltaT 1;
writeControl timeStep; writeInterval {max(1,niter/5):g}; purgeWrite 2;
writeFormat ascii; writePrecision 10; writeCompression off;
runTimeModifiable false;
functions
{{
    energia
    {{
        type scalarTransport;
        libs ("libsolverFunctionObjects.so");
        field theta;
        diffusivity viscosity;
        alphal {1/PR:.12g};
        alphat {1/PRT:.12g};
        executeControl timeStep;
        writeControl writeTime;
    }}
    centros
    {{
        type writeCellCentres;
        libs ("libfieldFunctionObjects.so");
        executeControl none;
        writeControl writeTime;
    }}
}}""")
    put(case,"system/fvSchemes", """ddtSchemes {default steadyState;}
gradSchemes {default cellLimited Gauss linear 1;}
divSchemes
{
 default none;
 div(phi,U) bounded Gauss linearUpwind grad(U);
 div(phi,k) bounded Gauss upwind;
 div(phi,omega) bounded Gauss upwind;
 div(phi,theta) bounded Gauss limitedLinear 1;
 div((nuEff*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes {default Gauss linear limited corrected 0.5;}
interpolationSchemes {default linear;}
snGradSchemes {default limited corrected 0.5;}
wallDist {method meshWave;}""")
    put(case,"system/fvSolution", """solvers
{
 p {solver GAMG; smoother GaussSeidel; tolerance 1e-8; relTol 0.05;}
 pcorr {$p; relTol 0;}
 "(U|k|omega)" {solver smoothSolver; smoother symGaussSeidel; tolerance 1e-7; relTol 0.1;}
 theta {solver smoothSolver; smoother symGaussSeidel; tolerance 1e-9; relTol 0.01;}
}
SIMPLE {nNonOrthogonalCorrectors 1; consistent yes;}
relaxationFactors
{
 fields {p 0.35;}
 equations {U 0.65; "(k|omega)" 0.65; theta 0.85;}
}""")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("caso", type=Path)
    p.add_argument("--h", type=float, default=2.6, help="Tamaño orientativo en mm")
    p.add_argument("--caudal", type=float, default=4.8, help="L/s")
    p.add_argument("--iter", type=int, default=350)
    p.add_argument("--laminar", action="store_true")
    a = p.parse_args()
    print(malla(a.caso, a.h), "celdas previstas")
    inputs(a.caso, a.caudal*.001, a.iter, not a.laminar)
