"""Brida PI01 nativa, con mallado por curvatura y elementos volumétricos T4."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.sparse import coo_matrix, csr_matrix, diags
from scipy.sparse.linalg import LinearOperator, cg, splu

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from cad.orugas6r.elasticidad_3d_r07 import Solido, GRADIENTES, guardar_campo, leer_malla, mallar, tensor, torsor
from cad.orugas6r.piezas_solidas_r07 import tomar_torsores


class TetraedroLineal(Solido):
    def integracion(self, e):
        det, derivadas = self.jacobiano(e, GRADIENTES)
        if np.any(det <= 1e-12):
            raise ArithmeticError(f"Jacobiano mínimo {det.min():.6g}")
        b = np.zeros((len(e),6,12))
        x,y,z = derivadas.transpose((2,0,1))
        b[:,0,0::3]=b[:,3,1::3]=b[:,5,2::3]=x
        b[:,1,1::3]=b[:,3,0::3]=b[:,4,2::3]=y
        b[:,2,2::3]=b[:,4,1::3]=b[:,5,0::3]=z
        return b,det/6

    def rigidez(self):
        ndof=3*len(self.puntos)
        K=csr_matrix((ndof,ndof))
        vol=np.zeros(len(self.puntos))
        D=tensor(self.E,self.nu)
        for i in range(0,len(self.elems),16000):
            e=self.elems[i:i+16000]
            b,v=self.integracion(e)
            k=((b.transpose((0,2,1))@D)@b)*v[:,None,None]
            pos=(3*e[:,:,None]+np.arange(3)).reshape(-1,12)
            K+=coo_matrix((k.ravel(),(np.repeat(pos,12,axis=1).ravel(),np.tile(pos,(1,12)).ravel())),
                          shape=K.shape).tocsr()
            np.add.at(vol,e.ravel(),np.repeat(v/4,4))
        return K,vol

    def tensiones(self, u):
        D=tensor(self.E,self.nu)
        t=np.empty(len(self.elems))
        for i in range(0,len(t),16000):
            e=self.elems[i:i+16000]
            b,_=self.integracion(e)
            estado=u.reshape(-1,3)[e].reshape(len(e),12)
            x,y,z,xy,yz,zx = (np.einsum("eij,ej->ei",b,estado)@D).T
            t[i:i+len(e)]=np.sqrt(((x-y)**2+(y-z)**2+(z-x)**2)/2+3*(xy**2+yz**2+zx**2))
        return t


def resolver_iterativo(K, f, p, libres, paso=3.):
    # Los agregados geométricos transfieren la respuesta global. Jacobi corrige los modos locales.
    bloque = np.floor((p-p.min(axis=0))/paso).astype(int)
    _, celdas = np.unique(bloque,axis=0,return_inverse=True)
    vinculos = celdas[libres//3]*3 + libres%3
    _, cols = np.unique(vinculos,return_inverse=True)
    P = coo_matrix((np.ones(len(cols)),(np.arange(len(cols)),cols))).tocsr()
    d = 1/K.diagonal()
    suavizado = P-.58*diags(d)@(K@P)
    traspuesta = suavizado.T.tocsr()
    gruesa = splu((traspuesta@K@suavizado).tocsc())
    def aplicar(x):
        return d*x + suavizado@gruesa.solve(traspuesta@x)
    iteraciones = 0
    def contar(_):
        nonlocal iteraciones
        iteraciones += 1
    x, error = cg(K,f,M=LinearOperator(K.shape,matvec=aplicar),rtol=3e-8,maxiter=4000,callback=contar)
    if error:
        raise ArithmeticError(f"PI01: iteraciones {iteraciones}; retorno {error}")
    return x,iteraciones


def calcular(salida, destino, gmsh, nivel, curvatura, malla=None):
    base = salida/"volumen3d/revision"
    ficha = json.loads((base/"cad/geometria_brazo_3d_r07.json").read_text())
    opciones = ("Mesh.MeshSizeFromPoints=0; Mesh.MeshSizeExtendFromBoundary=0; Mesh.MeshSizeMax=6;\n"
                f"Mesh.Algorithm=1; Mesh.MeshSizeFromCurvature={curvatura}; Mesh.MeshSizeMin=.20;\n")
    ruta = destino/nivel
    if malla is None:
        p,e = mallar(base/"cad/PI01.brep",ruta,6.,gmsh,orden=1,configuracion=opciones)
    else:
        ruta.mkdir(parents=True,exist_ok=True)
        p,e = leer_malla(malla,1)
    print(nivel,len(p),len(e),flush=True)
    if len(e)>330000:
        raise ArithmeticError("La malla de PI01 excede el piloto de 330 000 tetraedros.")
    s = TetraedroLineal(p,e,71700.,.33)
    K,v = s.rigidez()
    vb = ficha["piezas"]["PI01"]["volumen_mm3"]
    error_volumen = abs(v.sum()/vb-1)
    assert error_volumen < .06
    F,M,caso = tomar_torsores(salida,6,"fuerza")
    x,y,z = p.T
    fij = np.zeros(len(x),bool)
    for yi,zi in ((13.480,-.744),(-6.096,12.045),(-7.384,-11.302)):
        fij |= (x<.04)&(np.hypot(y-yi,z-zi)<3.25)
    fij |= (x<1.82)&(abs(np.hypot(y,z)-7.55)<.17)
    fijo = np.flatnonzero(fij)
    carga = np.flatnonzero((x>56.15)&(abs(y)>27)&(abs(z)>17))
    assert len(fijo)>=12 and len(carga)>=12
    f = np.zeros_like(p)
    f[carga] = torsor(p[carga],F,1000*M,[0.,0.,0.])
    libres = (3*np.setdiff1d(np.unique(e),fijo)[:,None]+np.arange(3)).ravel()
    u = np.zeros(f.size)
    u[libres], it = resolver_iterativo(K[libres,:][:,libres],f.ravel()[libres],p,libres)
    reaccion = (K@u).reshape(-1,3)-f
    error = np.linalg.norm(reaccion[fijo].sum(axis=0)+F)
    error_momento = np.linalg.norm(np.cross(p[fijo],reaccion[fijo]).sum(axis=0)+1000*M)
    assert error < .025 and error_momento < 2.5
    sigma = s.tensiones(u)
    guardar_campo(ruta/"campo.npz",s,u,sigma)
    (ruta/"malla.msh").unlink(missing_ok=True)
    return dict(caso=caso["caso"],instante_s=caso["t_s"],postura_deg=caso.get("q_deg"),
                fuerza_N=F.tolist(), momento_Nm=M.tolist(), elementos=len(e), nodos=len(p),
                sigma_max_MPa=float(sigma.max()),sigma_p99_MPa=float(np.percentile(sigma,99)),
                u_max_mm=float(np.linalg.norm(u.reshape(-1,3),axis=1).max()),iteraciones=it,
                error_volumen=float(error_volumen),error_equilibrio_N=float(error),error_momento_Nmm=float(error_momento),
                sha256_cad=ficha["sha256_cad"],archivo=f"{nivel}/campo.npz",curvatura=curvatura)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("salida",type=Path)
    p.add_argument("--gmsh",default="gmsh")
    p.add_argument("--curvatura",type=int,default=10)
    p.add_argument("--nivel",default="base")
    p.add_argument("--malla",type=Path)
    a=p.parse_args()
    base=a.salida/"volumen3d/revision/pi01"
    r=calcular(a.salida,base,a.gmsh,a.nivel,a.curvatura,a.malla)
    print(r,flush=True)
    (base/f"resumen_{a.nivel}.json").write_text(json.dumps(r,indent=2)+"\n")


if __name__=="__main__":
    main()
