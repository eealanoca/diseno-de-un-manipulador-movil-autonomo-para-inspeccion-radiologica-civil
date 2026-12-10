"""Convergencia del extremo torneado de AR22 con radios de fabricación candidatos."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from cad.orugas6r.elasticidad_3d_r07 import caras_externas, guardar_campo, mallar
from cad.orugas6r.pi01_solido_r07 import TetraedroLineal, resolver_iterativo


def carga_superficial(puntos, caras, flanco, intervalo):
    """Integra una tracción suave mediante tres puntos de Gauss en cada cara plana."""
    p = puntos[caras]
    centro = p[:, :3].mean(axis=1)
    x, y, z = centro.T
    marca = ((abs(z-2.5)<.025)&(x>5.38)&(y>39.25)&(y<46.05) if flanco
             else (x < -3.5)&(y>38.5)&(y<46.25))
    caras = caras[marca]
    p = p[marca]
    a = np.linalg.norm(np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0]),axis=1)/2
    nodal = np.zeros(len(puntos))
    for i in range(3):
        l = np.full(3,1/6)
        l[i] = 2/3
        base=l if caras.shape[1]==3 else np.r_[l*(2*l-1),4*l*np.roll(l,-1)]
        xq,yq,_ = np.einsum("j,ejk->ek", base, p).T
        s = np.clip((yq-intervalo[0])/(intervalo[1]-intervalo[0]),0,1.)
        w = np.clip((xq-5.43)/1.58,0,1.) if flanco else np.clip((-xq-3.8)/3.7,0,1.)/2
        ponderacion = a*np.sin(np.pi*s)**2*np.sin(np.pi*w)**2/3
        np.add.at(nodal, caras.ravel(), (ponderacion[:,None]*base).ravel())
    if nodal.sum()<=0:
        raise ArithmeticError("La malla carece de caras de aplicación del par.")
    return nodal/nodal.sum()


def par_unitario(p,e):
    caras,_=caras_externas(e)
    flanco=carga_superficial(p,caras,True,(39.5,45.85))
    proximal=carga_superficial(p,caras,False,(38.7,43.2))
    distal=carga_superficial(p,caras,False,(42.,46.3))
    proporcion=((flanco-proximal)@p[:,1])/((distal-proximal)@p[:,1])
    assert 0<proporcion<1
    dif=flanco-(1-proporcion)*proximal-proporcion*distal
    return -dif/(dif@p[:,0])


def calcular(cad, destino, h, par, gmsh, guardar, modo="puntos"):
    campo = f"""puntos_chavetero()=Point In BoundingBox{{4.99,38.99,-2.51,7.51,46.36,2.51}};
MeshSize{{puntos_chavetero()}}={h};
Mesh.MeshSizeFromPoints=1; Mesh.MeshSizeMin={h*.86};"""
    if modo=="caja":
        campo = f"""Field[1]=Box;
Field[1].VIn={h}; Field[1].VOut=2.5;
Field[1].XMin=4.75; Field[1].XMax=7.6;
Field[1].YMin=38.8; Field[1].YMax=46.5;
Field[1].ZMin=1.92; Field[1].ZMax=2.97;
Field[1].Thickness=.35;
Background Field=1;
Mesh.MeshSizeMin={h*.85}; Mesh.MeshSizeMax=2.5;
"""
    p,e = mallar(cad,destino,2.3,gmsh,6,opciones=campo,orden=1)
    if len(e) > 360000:
        raise ArithmeticError(f"Malla de {len(e)} tetraedros fuera del presupuesto del piloto.")
    s = TetraedroLineal(p,e,205000.,.30)
    K,v = s.rigidez()
    fuerza = np.zeros((len(p),3))
    fuerza[:,2] = par*1000*par_unitario(p,e)
    fijo = np.flatnonzero(p[:,1] < 28.0001)
    libres = (3*np.setdiff1d(np.unique(e),fijo)[:,None]+np.arange(3)).ravel()
    desplazamiento = np.zeros(3*len(p))
    desplazamiento[libres], it = resolver_iterativo(K[libres,:][:,libres],fuerza.ravel()[libres],p,libres,paso=1.35)
    reaccion = (K@desplazamiento-fuerza.ravel()).reshape(-1,3)
    momento = np.cross(p,fuerza).sum(axis=0)
    error = np.linalg.norm(np.cross(p[fijo],reaccion[fijo]).sum(axis=0)+momento)
    np.testing.assert_allclose(momento,[0.,par*1000,0.],atol=1e-6)
    assert error<.05
    sigma = s.tensiones(desplazamiento)
    x,y,z = p[e[:,:4]].mean(axis=1).T
    zona = (x>4.4)&(y>38.65)&(y<46.65)&(abs(z)<3.1)
    indice = np.flatnonzero(zona)[int(np.argmax(sigma[zona]))]
    banda_fija=(x>5.22)&(x<5.90)&(y>41.)&(y<44.5)&(z>2.60)&(z<3.04)
    volumen_elem=np.abs(np.linalg.det((p[e[:,1:]]-p[e[:,0,None]]).transpose(0,2,1)))/6
    promedio=float(np.average(sigma[banda_fija],weights=volumen_elem[banda_fija]))
    resultado = dict(h_local_mm=h, elementos=len(e), nodos=len(p), volumen_mm3=float(v.sum()),
                     max_chavetero_MPa=float(sigma[indice]), posicion_mm=[x[indice],y[indice],z[indice]],
                     max_modelo_MPa=float(sigma.max()), p995_chavetero_MPa=float(np.percentile(sigma[zona],99.5)),
                     fuerza_flanco_N=float(np.sum(fuerza[:,2][fuerza[:,2]>0])),
                     fuerza_neta_N=fuerza.sum(axis=0).tolist(), momento_Nm=(momento/1000).tolist(),
                     sigma_media_banda_MPa=promedio,elementos_banda=int(banda_fija.sum()),
                     error_momento_Nmm=float(error),iteraciones=it)
    if guardar:
        guardar_campo(destino/"campo.npz",s,desplazamiento,sigma)
    (destino/"malla.msh").unlink()
    return resultado


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida",type=Path)
    parser.add_argument("--gmsh",default="gmsh")
    parser.add_argument("--radio",type=float,default=.40)
    parser.add_argument("--tallas",nargs="+",type=float,default=[.75,.55,.44,.37])
    parser.add_argument("--modo",choices=("puntos","caja"),default="puntos")
    parser.add_argument("--continuar",action="store_true")
    a = parser.parse_args()
    destino = a.salida/"volumen3d/revision"
    cad = destino/"cad"
    fichas = json.loads((cad/"geometria_brazo_3d_r07.json").read_text())
    caso = json.loads((a.salida/"simulaciones_criticas/subconjuntos/resumen_subconjuntos_r07.json").read_text())["ejes_brazo"]["impacto"]["J5"]
    ruta = destino/f"chavetero_{a.radio:.2f}{'_refinado' if a.modo=='caja' else ''}"
    resumen = ruta/"resumen.json"
    registros=json.loads(resumen.read_text())["mallas"] if a.continuar and resumen.exists() else []
    for h in a.tallas:
        r = calcular(cad/f"AR22_cuello_{a.radio:.2f}.brep",ruta/f"h{h:.3f}",h,caso["T_Nm"],a.gmsh,True,a.modo)
        registros.append(r)
        print(r,flush=True)
        resumen.write_text(json.dumps(dict(sha256_cad=fichas["sha256_cad"],radio_mm=a.radio,
                                           caso=caso,mallas=registros),indent=2)+"\n")


if __name__ == "__main__":
    main()
