"""Elasticidad de sólidos tetraédricos 3D en N, mm y MPa."""

from dataclasses import dataclass
from pathlib import Path
import subprocess

import numpy as np
from scipy.sparse import coo_matrix, csr_matrix

GRADIENTES = np.array([[-1.,-1.,-1.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]])
ARISTAS = [(0,1),(1,2),(2,0),(0,3),(2,3),(1,3)]


def mallar(cad, destino, h, gmsh="gmsh", algoritmo=None, *, opciones="", orden=2, configuracion=None):
    destino.mkdir(parents=True, exist_ok=True)
    ruta = destino / "malla.msh"
    geo = destino / "malla.geo"
    relativo = Path(cad).resolve().as_posix()
    metodo = "" if algoritmo is None else f"Mesh.Algorithm = {algoritmo};\n"
    estandar=(f'{metodo}'
                   f'Mesh.MeshSizeMin={h*.7};\nMesh.MeshSizeMax={h};\n'
                   'Mesh.MeshSizeFromCurvature=0;\nMesh.MeshSizeFromPoints=0;\n'
                   f'Mesh.MeshSizeExtendFromBoundary=0;\nMesh.ElementOrder={orden};\nMesh.SecondOrderLinear=1;\n'
                   'Mesh.MshFileVersion=2.2;\n'+opciones)
    contenido=configuracion if configuracion is not None else estandar
    geo.write_text(f'SetFactory("OpenCASCADE");\nMerge "{relativo}";\n'+contenido.rstrip()+"\n",encoding="utf-8")
    with (destino/"gmsh.log").open("w",encoding="utf-8") as log:
        subprocess.run([gmsh,str(geo),"-3","-format","msh2","-o",str(ruta)],check=True,stdout=log,stderr=subprocess.STDOUT)
    return leer_malla(ruta,orden)


def leer_malla(ruta, orden):
    ids, pts, elems = [], [], []
    with ruta.open(encoding="utf-8") as f:
        for l in f:
            if l.strip()=="$Nodes":
                for _ in range(int(next(f))):
                    i,x,y,z = next(f).split()
                    ids.append(int(i))
                    pts.append((float(x),float(y),float(z)))
            elif l.strip()=="$Elements":
                for _ in range(int(next(f))):
                    _,tipo,etiquetas,*datos = map(int,next(f).split())
                    if tipo==(11 if orden==2 else 4):
                        elems.append(datos[etiquetas:])
    remapa = {i:j for j,i in enumerate(ids)}
    return np.asarray(pts),np.array([[remapa[i] for i in e] for e in elems],dtype=np.int32)


def prisma(rangos, eje, pared, h):
    """Malla barrida cuadrática de una sección hueca de paredes rectas."""
    desde,hasta=np.asarray(rangos)
    ejes=[]
    for j,(a,b) in enumerate(zip(desde,hasta)):
        if j==eje:
            ejes.append(np.linspace(a,b,int(np.ceil((b-a)/h))+1))
        else:
            central=np.linspace(a+pared,b-pared,int(np.ceil((b-a-2*pared)/h))+1)
            ejes.append(np.r_[a,central,b])
    pts,eq,ts=[],{},[]
    plantillas=((0,1,2,6),(0,2,3,6),(0,3,7,6),(0,7,4,6),(0,4,5,6),(0,5,1,6))
    vertices=np.array(((0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1)))
    resto=[j for j in range(3) if j!=eje]
    for indice in np.ndindex(*(len(e)-1 for e in ejes)):
        if all(0<indice[j]<len(ejes[j])-2 for j in resto):
            continue
        puntos=[tuple(ejes[j][i] for j,i in enumerate(k)) for k in vertices+indice]
        for pat in plantillas:
            p=np.array([puntos[j] for j in pat])
            if np.linalg.det((p[1:]-p[0]).T)<0:
                p[[1,2]]=p[[2,1]]
            t=[]
            for xyz in [*p,*[(p[i]+p[j])/2 for i,j in ARISTAS]]:
                k=tuple(np.round(xyz,9))
                if k not in eq:
                    eq[k]=len(pts)
                    pts.append(k)
                t.append(eq[k])
            ts.append(t)
    return np.array(pts),np.array(ts,dtype=np.int32)


def forma(l):
    d = np.empty((10,3))
    n = np.empty(10)
    d[:4]=(4*l[:,None]-1)*GRADIENTES
    n[:4]=l*(2*l-1)
    for k,(i,j) in enumerate(ARISTAS,4):
        d[k]=4*(l[i]*GRADIENTES[j]+l[j]*GRADIENTES[i])
        n[k]=4*l[i]*l[j]
    return n,d


def cuadratura():
    a,b = .5854101966249685,.1381966011250105
    for j in range(4):
        l=np.full(4,b)
        l[j]=a
        yield forma(l)


def tensor(e, nu):
    g = e/(2*(1+nu))
    lam = e*nu/((1+nu)*(1-2*nu))
    d = np.diag([2*g]*3+[g]*3)
    d[:3,:3] += lam
    return d


@dataclass
class Solido:
    puntos: np.ndarray
    elems: np.ndarray
    E: float
    nu: float

    def jacobiano(self, conectividad, grad):
        p = self.puntos[conectividad]
        j = np.einsum("eai,aj->eij",p,grad)
        det=np.linalg.det(j)
        return det, np.einsum("ai,eij->eaj",grad,np.linalg.inv(j))

    def deformacion(self, derivada):
        b=np.zeros((len(derivada),6,30))
        x,y,z = derivada.transpose((2,0,1))
        b[:,0,0::3]=x
        b[:,1,1::3]=y
        b[:,2,2::3]=z
        b[:,3,0::3]=y
        b[:,3,1::3]=x
        b[:,4,1::3]=z
        b[:,4,2::3]=y
        b[:,5,2::3]=x
        b[:,5,0::3]=z
        return b

    def rigidez(self):
        dof=3*len(self.puntos)
        K=csr_matrix((dof,dof))
        vol=np.zeros(len(self.puntos))
        D=tensor(self.E,self.nu)
        for inicio in range(0,len(self.elems),1200):
            e=self.elems[inicio:inicio+1200]
            k0=np.zeros((len(e),30,30))
            v0=np.zeros((len(e),10))
            for n,g in cuadratura():
                det,d=self.jacobiano(e,g)
                if np.any(det<=1e-12):
                    raise ArithmeticError(f"Jacobian no positivo: {np.min(det)}")
                peso=det/24
                b=self.deformacion(d)
                k0 += ((b.transpose((0,2,1))@D)@b)*peso[:,None,None]
                v0 += peso[:,None]*n
            pos=(3*e[:,:,None]+np.arange(3)).reshape(-1,30)
            fila=np.repeat(pos,30,axis=1)
            col=np.tile(pos,(1,30))
            K += coo_matrix((k0.ravel(),(fila.ravel(),col.ravel())),shape=K.shape).tocsr()
            np.add.at(vol,e.ravel(),v0.ravel())
        return K,vol

    def tensiones(self, u):
        D=tensor(self.E,self.nu)
        t=np.zeros(len(self.elems))
        for inicio in range(0,len(self.elems),1500):
            e=self.elems[inicio:inicio+1500]
            estado=u.reshape(-1,3)[e].reshape(-1,30)
            salida=t[inicio:inicio+len(e)]
            for _,g in cuadratura():
                _,d=self.jacobiano(e,g)
                s=(self.deformacion(d)@estado[...,None])[...,0]@D
                x,y,z,xy,yz,zx=s.T
                vm=np.sqrt(((x-y)**2+(y-z)**2+(z-x)**2)/2+3*(xy**2+yz**2+zx**2))
                np.maximum(vm,salida,out=salida)
        return t


def torsor(puntos, f, m, origen):
    """Devuelve fuerzas nodales que conservan F y M respecto al origen."""
    r=np.asarray(puntos)-np.asarray(origen)
    largo=max(np.linalg.norm(r,axis=1).max(),1.)
    x,y,z=(r/largo).T
    cero=np.zeros(len(r))
    matriz=np.concatenate((np.repeat(np.eye(3)[:,None,:],len(r),axis=1),
                           np.array([[cero,-z,y],[z,cero,-x],[-y,x,cero]]).transpose((0,2,1))),axis=0).reshape(6,-1)
    w=np.r_[f,np.asarray(m)/largo]
    carga=matriz.T@np.linalg.solve(matriz@matriz.T,w)
    np.testing.assert_allclose(matriz@carga,w,atol=1e-8)
    return carga.reshape(-1,3)


def extremos(solido, eje):
    p=solido.puntos[:,eje]
    return np.flatnonzero(abs(p-p.min())<.015),np.flatnonzero(abs(p-p.max())<.015)


def caras_externas(elems):
    bordes=np.array([[0,1,2,4,5,6],[0,3,1,7,9,4],[1,3,2,9,8,5],[2,3,0,8,7,6]])
    bordes = bordes if elems.shape[1] == 10 else bordes[:,:3]
    caras=elems[:,bordes].reshape(-1,bordes.shape[1])
    _,i,c=np.unique(np.sort(caras[:,:3],axis=1),axis=0,return_index=True,return_counts=True)
    inds=i[c==1]
    return caras[inds],inds//4


def guardar_campo(ruta,solido,u,sigma):
    np.savez_compressed(ruta,puntos=solido.puntos,elementos=solido.elems,
                        u_mm=u.reshape(-1,3),von_mises_MPa=sigma)
