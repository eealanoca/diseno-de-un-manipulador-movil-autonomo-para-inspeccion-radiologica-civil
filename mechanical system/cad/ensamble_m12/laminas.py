"""Láminas isométricas con grupos y vistas explosionadas del CAD E04."""
import argparse
from collections import Counter
import csv
from pathlib import Path

import numpy as np
import vtk
from PIL import Image, ImageDraw, ImageFont
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy

W,H=1580,920
BASE="#203742"
FONTS=Path("/usr/share/fonts/truetype/msttcorefonts")
BOLD=ImageFont.truetype(str(FONTS/"timesbd.ttf"),35)
HEAD=ImageFont.truetype(str(FONTS/"timesbd.ttf"),23)
BODY=ImageFont.truetype(str(FONTS/"Times_New_Roman.ttf"),20)
SMALL=ImageFont.truetype(str(FONTS/"Times_New_Roman.ttf"),17)
GROUPS={
 "casco":("Casco y bastidor","Piso, largueros, registros, tapas y anclajes", "#667a89"),
 "orugas":("Tracción y frenos","Eslabones, rueda, tensor, motorreductor, frenos y tornillería","#314a5a"),
 "apoyos":("Estabilizadores","Módulos abatibles y puntales de apoyo","#ae7848"),
 "brazo":("Manipulador 6R","J1–J6, reductores, juntas, rodamientos y fijaciones","#ca7435"),
 "pinza":("Pinza y lastre","Correderas, mordazas, seguro y portacarga de ensayo","#9d4c46"),
 "potencia":("Batería y protecciones","Módulo LFP 8S2P, BMS, precarga, fusibles y contactores","#4d8b69"),
 "control":("Electrónica y arnés","PC01, Raspberry Pi, Teensy, CAN y ramales de servicio","#4679ab"),
 "sensores":("Sensores","LiDAR, cámara, detector gamma, fijaciones y registros","#795b97"),
 "termico":("Conversión y refrigeración","Cincon, HBL210, ventilador, juntas y conducto E04","#408c8f"),
}
IDS={key:str(i+1) for i,key in enumerate(GROUPS)}


def rgb(h):
    return tuple(int(h[i:i+2],16)/255 for i in (1,3,5))


def poliedro(faces):
    pp=vtk.vtkPoints()
    pp.SetData(numpy_to_vtk(np.ascontiguousarray(faces.reshape(-1,3)),deep=True))
    cc=vtk.vtkCellArray()
    cc.SetData(numpy_to_vtkIdTypeArray(np.arange(0,len(faces)*3+1,3,dtype=np.int64),deep=True),
               numpy_to_vtkIdTypeArray(np.arange(len(faces)*3,dtype=np.int64),deep=True))
    pd=vtk.vtkPolyData()
    pd.SetPoints(pp);pd.SetPolys(cc)
    clean=vtk.vtkCleanPolyData()
    clean.SetInputData(pd)
    clean.Update()
    if len(faces)>65000:
        dec=vtk.vtkQuadricDecimation()
        dec.SetInputConnection(clean.GetOutputPort())
        dec.SetTargetReduction(1-65000/len(faces))
        dec.Update()
        return dec.GetOutput()
    return clean.GetOutput()


def offsets(g,s):
    if g=="orugas":
        return (0,235 if s.endswith("I") else -235,0)
    if g=="apoyos":
        return (-175,200 if s=="I" else -200,0)
    return {"casco":(0,0,0),"brazo":(0,0,225),"pinza":(185,-55,205),
            "potencia":(-200,-60,135),"control":(-120,190,165),
            "sensores":(220,-125,165),"termico":(245,115,65)}[g]


class Tablero:
    def __init__(self,out):
        self.out=out
        self.r=vtk.vtkRenderer()
        self.r.SetViewport(.024,.077,.726,.88)
        self.r.SetBackground(1,1,1)
        self.w=vtk.vtkRenderWindow()
        self.w.AddRenderer(self.r)
        self.w.SetSize(W,H);self.w.SetOffScreenRendering(1);self.w.SetMultiSamples(4)
        self.cap=vtk.vtkWindowToImageFilter()
        self.cap.SetInput(self.w)
        self.cap.ReadFrontBufferOff()
        self.cap.ShouldRerenderOff()
        self.actors={}
        with np.load(out/"geometria_ensamble_e04.npz") as data:
            for k in data.files:
                g,s=k.split("__")
                mapper=vtk.vtkPolyDataMapper()
                mapper.SetInputData(poliedro(data[k]))
                actor=vtk.vtkActor()
                actor.SetMapper(mapper)
                p=actor.GetProperty()
                p.SetColor(rgb(GROUPS[g][2]));p.SetDiffuse(.71);p.SetAmbient(.30)
                p.SetSpecular(.08);p.SetSpecularPower(15)
                self.r.AddActor(actor)
                self.actors[g,s]=actor
        with (out/"inventario_ensamble_e04.csv").open(newline="") as f:
            self.conteo=Counter((r["conjunto"],r["subconjunto"]) for r in csv.DictReader(f))

    def render(self,name,titulo,subtitulo,sel,explosion=None):
        cloud=[]
        callouts={}
        for (g,s),obj in self.actors.items():
            key=(g,s)
            obj.SetVisibility(key in sel)
            obj.SetPosition(*(explosion.get(key,(0,0,0)) if explosion else (0,0,0)))
            if key in sel:
                bounds=np.asarray(obj.GetBounds()).reshape(3,2)
                cloud.append(bounds)
                legend=g if len(sel)>11 else s
                center=bounds.mean(axis=1)
                if legend not in callouts or (g=="orugas" and s.startswith("Tracción")):
                    callouts[legend]=center
        box=np.asarray(cloud)
        center=.5*(box[:,:,0].min(axis=0)+box[:,:,1].max(axis=0))
        span=float(np.max(np.ptp(np.concatenate([a.T for a in cloud]),axis=0)))
        cam=self.r.GetActiveCamera()
        cam.ParallelProjectionOn()
        cam.SetPosition(*(center+span*np.array([1.14,-1.42,1.02])))
        cam.SetFocalPoint(*center)
        cam.SetViewUp(0,0,1)
        cam.SetParallelScale(.66*span)
        self.r.ResetCameraClippingRange()
        self.w.Render()
        self.cap.Modified();self.cap.Update()
        pixels=vtk_to_numpy(self.cap.GetOutput().GetPointData().GetScalars())
        escena=Image.fromarray(pixels.reshape(H,W,3)[::-1],"RGB")
        dibujo=(int(W*.024)+1,int(H*.12)+1,int(W*.726)-1,int(H*.923)-1)
        im=Image.new("RGB",(W,H),"white")
        im.paste(escena.crop(dibujo),dibujo[:2])
        d=ImageDraw.Draw(im)
        d.text((36,28),titulo,font=BOLD,fill=BASE)
        d.text((36,76),subtitulo,font=BODY,fill="#4e6772")
        d.line((36,107,W-38,107),fill="#aabdc6",width=2)
        d.rectangle((1155,132,W-34,H-69),fill="#f2f6f7",outline="#c0d2d9")
        d.text((1178,151),"Identificación de conjuntos",font=HEAD,fill=BASE)
        nombres=([k for k in GROUPS if k in callouts] if len(sel)>11 else
                 list(dict.fromkeys(s for g,s in sel)))
        for i,key in enumerate(nombres):
            grupo=next(g for g,s in sel if g==key or s==key)
            tag=IDS[grupo] if len(sel)>11 else str(i+1)
            p=callouts[key]
            self.r.SetWorldPoint(*p,1.)
            self.r.WorldToDisplay()
            x,y,_=self.r.GetDisplayPoint()
            y=H-y
            if explosion or len(sel)<=11:
                dx=35 if i%2 else -29
                dy=-23 if i%3 else 23
                d.line((x,y,x+dx,y+dy),fill="#446372",width=2)
                xx,yy=x+dx,y+dy
                d.ellipse((xx-12,yy-12,xx+12,yy+12),fill=GROUPS[grupo][2],outline="#fff",width=1)
                d.text((xx,yy),tag,font=SMALL,fill="white",anchor="mm")
            label,desc,col=GROUPS[grupo] if len(sel)>11 else (key,GROUPS[grupo][1],GROUPS[grupo][2])
            row=190+i*min(71,588/max(1,len(nombres)))
            d.rectangle((1179,row+4,1197,row+22),fill=col)
            d.text((1210,row),f"{tag}   {label}",font=HEAD,fill=BASE)
            if len(nombres)<=9:
                count=sum(n for (g,s),n in self.conteo.items() if (g==grupo if len(sel)>11 else (g==grupo and s==key)))
                d.text((1210,row+28),f"{count} posiciones o rutas CAD",font=SMALL,fill="#496471")
        d.line((36,H-57,W-38,H-57),fill="#aabdc6",width=2)
        d.text((36,H-40),"AETHER   /   R07-E04   /   Geometría FreeCAD",font=SMALL,fill=BASE)
        d.text((W-35,H-40),"Proyección isométrica · desplazamientos de despiece",font=SMALL,
               fill=BASE,anchor="ra")
        im.save(self.out/(name+".png"))


def main(out):
    panel=Tablero(out)
    todo=list(panel.actors)
    panel.render("ensamble_integrado","AETHER · Ensamble integrado",
                "Configuración R07-E04, gabinete cerrado y brazo en estiba",todo)
    panel.render("explosion_general","AETHER · Despiece por sistema",
                "Separación de conjuntos desde las posiciones de montaje",todo,{k:offsets(*k) for k in todo})
    casos=(
      ("traccion",{"orugas","apoyos"},"Orugas, frenos y estabilizadores"),
      ("manipulador",{"brazo","pinza"},"Manipulador, muñeca y pinza"),
      ("gabinete",{"potencia","control"},"Batería, protecciones, electrónica y arnés"),
      ("enfriamiento",{"termico","sensores"},"Conversión térmica e instrumentación"),
    )
    for name,grupos,titulo in casos:
        sel=[k for k in todo if k[0] in grupos]
        offsets_sub={}
        for i,k in enumerate(sel):
            if name=="manipulador":
                delta=(34*i,24*(i%3-1),45*i)
            else:
                delta=(42*(i%3-1),95*(i//3-1),44*i)
            offsets_sub[k]=delta
        panel.render("explosion_"+name,titulo,"Montajes separados desde la posición del CAD",sel,offsets_sub)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("salida",type=Path)
    main(p.parse_args().salida.resolve())
