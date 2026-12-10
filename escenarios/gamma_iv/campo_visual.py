"""Campo continuo de presentación. Los cálculos conservan los tallies nativos."""
import argparse
from pathlib import Path
from xml.etree import ElementTree as ET
import json
import os
from hashlib import sha256

import numpy as np
from scipy.spatial import cKDTree
from scipy.ndimage import minimum_filter
import vtk
from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy

ESCENARIO=Path(os.environ.get("AETHER_ESCENARIO_GAMMA",Path(__file__).resolve().parent))
RECINTO=json.loads((ESCENARIO/"recinto.json").read_text())
MALLA_FINA=RECINTO["revision"] in ("M06","M07","M08","M09","M10","M11","M12")
PASO=.08 if MALLA_FINA else .10
RADIO=.46 if MALLA_FINA else .52
SIGMA=.19 if MALLA_FINA else .17
NIVEL_MIN=-3.15


def obstaculos():
    for b in RECINTO["cajas"].values():
        if b["material"]=="reserva":
            continue
        a,c,d,e=b["xmin_ymin_xmax_ymax_m"]
        limite=a-e+b["chaflan_noroeste_m"] if "chaflan_noroeste_m" in b else None
        yield np.array([a,c,b.get("zmin_m",0)]),np.array([d,e,b["altura_m"]]),limite


SOLIDOS=list(obstaculos())


def libre(p):
    mask=np.ones(p.shape[:-1],dtype=bool)
    for lo,hi,limite in SOLIDOS:
        material=((p>=lo)&(p<=hi)).all(axis=-1)
        if limite is not None:
            material &= p[...,0]-p[...,1]>=limite
        mask &= ~material
    return mask


def visibles(a,b):
    """Cada segmento de interpolación se recorta contra cajas sólidas."""
    a,b=np.broadcast_arrays(a,b)
    shape=a.shape[:-1]
    a,b=a.reshape(-1,3),b.reshape(-1,3)
    delta=b-a
    quieto=abs(delta)<1e-13
    v=np.where(quieto,1.,delta)
    mn,mx=np.minimum(a,b),np.maximum(a,b)
    visible=np.ones(len(a),dtype=bool)
    if not len(a):
        return visible.reshape(shape)
    n0,x1=mn.min(axis=0),mx.max(axis=0)
    for lo,hi,limite in SOLIDOS:
        if (n0>hi).any() or (x1<lo).any():
            continue
        indices=np.flatnonzero(visible &
            (mn[:,0]<=hi[0])&(mx[:,0]>=lo[0]) &
            (mn[:,1]<=hi[1])&(mx[:,1]>=lo[1]) &
            (mn[:,2]<=hi[2])&(mx[:,2]>=lo[2]))
        if not len(indices):
            continue
        origen,d,tiny=a[indices],v[indices],quieto[indices]
        sa=(lo-origen)/d
        sb=(hi-origen)/d
        ta=np.where(tiny,-np.inf,np.minimum(sa,sb)).max(axis=-1)
        tb=np.where(tiny,np.inf,np.maximum(sa,sb)).min(axis=-1)
        fuera=((origen<lo)|(origen>hi))&tiny
        ta,tb=np.maximum(ta,0),np.minimum(tb,1)
        bloqueado=(ta<=tb)&~fuera.any(axis=-1)
        if limite is not None and bloqueado.any():
            k=np.flatnonzero(bloqueado)
            p0=origen[k,0]-origen[k,1]
            slope=delta[indices[k],0]-delta[indices[k],1]
            bloqueado[k]=np.maximum(p0+ta[k]*slope,p0+tb[k]*slope)>=limite
        visible[indices[bloqueado]]=False
    return visible.reshape(shape)


def leer_archivo(path):
    with np.load(path) as f:
        centers=[(f[k][1:]+f[k][:-1])/2 for k in ("x_m","y_m","z_m")]
        positions=np.stack(np.meshgrid(*centers,indexing="ij"),axis=-1).reshape(-1,3)
        tasa=f["tasa_uGy_s"].transpose(1,2,0).ravel()*.0036
        sigma=f["sigma_uGy_s"].transpose(1,2,0).ravel()*.0036
    return centers,positions,tasa,sigma


def interpolar(xyz,values,sigma):
    use=libre(xyz)&(values>0)&(sigma<=values)
    train=xyz[use]
    log=np.log10(values[use])
    if not len(train):
        raise ValueError("El campo no tiene muestras de aire utilizables.")
    search=cKDTree(train)
    shape=(*RECINTO["limites_m"],RECINTO["altura_m"])
    axes=[np.arange(PASO/2,s,PASO) for s in shape]
    points=np.stack(np.meshgrid(*axes,indexing="ij"),axis=-1).reshape(-1,3)
    interpolado=np.full(len(points),np.nan)
    inside=np.flatnonzero(libre(points))
    for chunk in np.array_split(inside,max(1,len(inside)//8192)):
        p=points[chunk]
        ds,ix=search.query(p,k=min(28 if MALLA_FINA else 24,len(train)))
        if ds.ndim==1:
            ds,ix=ds[:,None],ix[:,None]
        ok=(ds<=RADIO)&visibles(p[:,None,:],train[ix])
        nearest=np.min(np.where(ok,ds,np.inf),axis=1)
        weighted=np.exp(-ds**2/(2*SIGMA**2))*ok
        total=weighted.sum(axis=1)
        suficiente=(ok.sum(axis=1)>=3)&(nearest<.40)&(total>1e-12)
        interpolado[chunk[suficiente]]=np.sum(weighted[suficiente]*log[ix[suficiente]],axis=1)/total[suficiente]
    shape=tuple(len(a) for a in axes)
    values=interpolado.reshape(shape)
    return axes,values,int(use.sum())


def raw_vtr(path,centers,dose,sigma):
    dims=tuple(len(c) for c in centers)
    ext=" ".join(f"0 {n-1}" for n in dims)
    root=ET.Element("VTKFile",type="RectilinearGrid",version="1.0",byte_order="LittleEndian")
    grid=ET.SubElement(root,"RectilinearGrid",WholeExtent=ext)
    piece=ET.SubElement(grid,"Piece",Extent=ext)
    fields=ET.SubElement(piece,"PointData",Scalars="tasa_Gy_h")
    for k,v in (("tasa_Gy_h",dose),("sigma_Gy_h",sigma)):
        array=ET.SubElement(fields,"DataArray",type="Float64",Name=k,format="ascii")
        array.text=" ".join(f"{n:.11g}" for n in v.reshape(dims).ravel(order="F"))
    sub=ET.SubElement(piece,"Coordinates")
    for k,v in zip(("x_m","y_m","z_m"),centers):
        a=ET.SubElement(sub,"DataArray",type="Float64",Name=k,format="ascii")
        a.text=" ".join(f"{n:.8g}" for n in v)
    ET.ElementTree(root).write(path,encoding="utf-8",xml_declaration=True)


def malla(axes,log,path):
    img=vtk.vtkImageData()
    img.SetDimensions(*log.shape)
    img.SetOrigin(*(a[0] for a in axes))
    img.SetSpacing(PASO,PASO,PASO)
    vals=np.nan_to_num(log,nan=NIVEL_MIN)
    for k,content in (("tasa_visual_Gy_h",np.where(np.isfinite(log),10.**vals,0.)),
                      ("soporte",np.isfinite(log).astype("u1")),("log_visual",vals)):
        arr=numpy_to_vtk(content.ravel(order="F"),deep=True)
        arr.SetName(k)
        img.GetPointData().AddArray(arr)
    img.GetPointData().SetActiveScalars("tasa_visual_Gy_h")
    w=vtk.vtkXMLImageDataWriter()
    w.SetFileName(str(path))
    w.SetInputData(img)
    w.SetDataModeToBinary()
    assert w.Write()==1
    img.GetPointData().SetActiveScalars("log_visual")
    return img


def contornos(img,axes,log,niveles):
    out=[]
    shape=np.array(log.shape)
    safe=minimum_filter(np.isfinite(log).astype("u1"),size=3,mode="constant")>0
    origin=np.array([ax[0] for ax in axes])
    for level in niveles:
        iso=vtk.vtkFlyingEdges3D()
        iso.SetInputData(img)
        iso.SetValue(0,np.log10(level))
        iso.ComputeNormalsOff()
        iso.Update()
        ref=iso.GetOutput()
        if ref.GetNumberOfPolys()==0:
            continue
        smooth=vtk.vtkWindowedSincPolyDataFilter()
        smooth.SetInputData(ref)
        smooth.SetNumberOfIterations(12)
        smooth.SetPassBand(.14)
        smooth.BoundarySmoothingOff()
        smooth.NormalizeCoordinatesOn()
        smooth.Update()
        dec=vtk.vtkQuadricDecimation()
        dec.SetInputConnection(smooth.GetOutputPort())
        dec.SetTargetReduction(max(0,.97-1350/ref.GetNumberOfPolys()))
        dec.Update()
        poly=dec.GetOutput()
        p=vtk_to_numpy(poly.GetPoints().GetData())
        faces=vtk_to_numpy(poly.GetPolys().GetData()).reshape(-1,4)[:,1:]
        p=p.round(4)
        verts=p[faces]
        loc=np.concatenate((verts,verts.mean(axis=1,keepdims=True)),axis=1)
        ijk=np.clip(np.rint((loc-origin)/PASO).astype(int),0,shape-1)
        good=libre(loc).all(axis=1)&safe[ijk[...,0],ijk[...,1],ijk[...,2]].all(axis=1)
        good &= visibles(verts[:,[0,1,2]],verts[:,[1,2,0]]).all(axis=1)
        good &= visibles(verts,verts.mean(axis=1,keepdims=True)).all(axis=1)
        a,b,c=verts.transpose(1,0,2)
        good&=np.linalg.norm(np.cross(b-a,c-a),axis=1)>1e-7
        if not good.any():
            continue
        used,ids=np.unique(faces[good],return_inverse=True)
        out.append(dict(tasa=level,vertices=np.round(p[used],4).tolist(),caras=ids.reshape(-1,3).tolist()))
    return out


def generar(out):
    path=out/"campo/campo_si.npz"
    centers,pts,d,s=leer_archivo(path)
    raw_vtr(out/"campo_openmc.vtr",centers,d,s)
    axes,v,n=interpolar(pts,d,s)
    img=malla(axes,v,out/"campo_visual.vti")
    shapes=contornos(img,axes,v,(.10,1.,10.,100.,1000.,8000.))
    _,p2,d2,s2=leer_archivo(out/"sumergido/campo_si.npz")
    raw_vtr(out/"campo_sumergido_openmc.vtr",centers,d2,s2)
    raw=libre(pts)&(d>0)
    np.savez_compressed(out/"campo_visual.npz",x_m=axes[0],y_m=axes[1],z_m=axes[2],log_visual=v)
    info=dict(paso_m=PASO,sigma_m=SIGMA,radio_m=RADIO,puntos_nativos=n,puntos_continuos=int(np.isfinite(v).sum()),
              niveles=[o["tasa"] for o in shapes],triangulos_por_nivel=[len(o["caras"]) for o in shapes],
              malla=tuple(len(a) for a in axes),campo_sha256=sha256(path.read_bytes()).hexdigest(),
              celdas_aire=int(libre(pts).sum()),elevado_aire_con_puntuacion=int(raw.sum()),
              sumergido_aire_con_puntuacion=int((libre(p2)&(d2>0)).sum()),
              sumergido_pico_aire_Gy_h=float(d2[libre(p2)].max()),
              elevado_pico_aire_Gy_h=float(d[libre(pts)].max()))
    assert len(shapes)>=4
    (out/"superficies.json").write_text(json.dumps(shapes,separators=(",",":"))+"\n")
    (out/"procesamiento_visual.json").write_text(json.dumps(info,indent=2)+"\n")
    print(info,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("salida",type=Path)
    generar(p.parse_args().salida)
