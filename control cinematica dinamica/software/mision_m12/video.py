"""Genera cuatro vistas sincronizadas de la referencia MultiBody y los sensores."""
import argparse
import json
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont
import vtk
from vtk.util.numpy_support import vtk_to_numpy

from telemetria import MisionVista, rectangulo

W, H = 1280, 800
INK, SUB, TEAL = "#203541", "#536b77", "#087788"
FONT = Path("/usr/share/fonts/truetype/msttcorefonts")
TITLE = ImageFont.truetype(str(FONT / "timesbd.ttf"), 31)
LABEL = ImageFont.truetype(str(FONT / "timesbd.ttf"), 22)
SMALL = ImageFont.truetype(str(FONT / "Times_New_Roman.ttf"), 17)
MICRO = ImageFont.truetype(str(FONT / "Times_New_Roman.ttf"), 14)
PANELS = [(28,90,608,425),(640,90,1252,425),(28,474,608,750),(640,474,1252,750)]


def rgb(hexcolor):
    return tuple(int(hexcolor[i:i+2],16)/255 for i in (1,3,5))


def actor(poly, color, opacity=1.):
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputData(poly)
    obj = vtk.vtkActor()
    obj.SetMapper(mapper)
    prop = obj.GetProperty()
    prop.SetColor(color)
    prop.SetOpacity(opacity)
    prop.SetAmbient(.32)
    prop.SetDiffuse(.65)
    return obj


def solid_box(b):
    source=vtk.vtkCubeSource()
    x,y,z=b["lo"]
    X,Y,Z=b["hi"]
    source.SetBounds(x,X,y,Y,z,Z)
    source.Update()
    return actor(source.GetOutput(),rgb(b["color"]),b["opacidad"])


def surface(points, faces, color, opacity):
    pt=vtk.vtkPoints()
    cells=vtk.vtkCellArray()
    for p in points:
        pt.InsertNextPoint(*p)
    for f in faces:
        cells.InsertNextCell(len(f))
        for i in f:
            cells.InsertCellPoint(int(i))
    poly=vtk.vtkPolyData()
    poly.SetPoints(pt)
    poly.SetPolys(cells)
    normals=vtk.vtkPolyDataNormals()
    normals.SetInputData(poly)
    normals.AutoOrientNormalsOn()
    normals.Update()
    return actor(normals.GetOutput(),rgb(color),opacity)


def block(b):
    if "perfil" not in b:
        return solid_box(b)
    pp=b["perfil"]
    n=len(pp)
    verts=[[*q,z] for z in (b["lo"][2],b["hi"][2]) for q in pp]
    faces=[list(reversed(range(n))),list(range(n,2*n))]
    for i in range(n):
        j=(i+1)%n
        faces.append([i,j,n+j,n+i])
    return surface(verts,faces,b["color"],b["opacidad"])


def estructura(b):
    k=b["nombre"]
    if k!="bastidor_transferencia" and not k.startswith("soporte_pistones_"):
        return [block(b)]
    x,y,z=b["lo"]
    X,Y,Z=b["hi"]
    parts=[]
    for a in (x,X-.055):
        for c in (y,Y-.055):
            parts.append(dict(b,lo=[a,c,z],hi=[a+.055,c+.055,Z]))
    for top in (.24,1.73,Z):
        if top>Z+.01:
            continue
        for a in (x,X-.045):
            parts.append(dict(b,lo=[a,y,top-.06],hi=[a+.045,Y,top]))
        for c in (y,Y-.045):
            parts.append(dict(b,lo=[x,c,top-.06],hi=[X,c+.045,top]))
    return [block(p) for p in parts]


def projection(scene, pos, point, up):
    camera=scene.GetActiveCamera()
    camera.SetPosition(*pos)
    camera.SetFocalPoint(*point)
    camera.SetViewUp(*up)
    scene.ResetCameraClippingRange()


def stage(t, e):
    if t < 1:
        return "Salida"
    if t < e["Laberinto"]:
        return "Tramo oeste del laberinto"
    if t < e["Aproximación"]:
        return "Giro y tramo norte"
    if t < e["Inspección"]:
        return "Aproximación al transferidor"
    if t <= e["Confirmación"]:
        return "Inspección con la base detenida"
    return "Retorno a la base"


class VisorVideo:
    def __init__(self, source):
        self.m=source
        self.window=vtk.vtkRenderWindow()
        self.window.SetOffScreenRendering(1)
        self.window.SetSize(W,H)
        self.window.SetMultiSamples(0)
        self.scene=[]
        for x,y,X,Y in [PANELS[1],PANELS[3]]:
            r=vtk.vtkRenderer()
            r.SetViewport(x/W,(H-Y)/H,X/W,(H-y)/H)
            r.SetBackground(.82,.87,.90)
            self.window.AddRenderer(r)
            self.scene.append(r)
        mapping,cam=self.scene
        self.corte=[]
        for b in self.m.escena["elevado"]:
            name=b["nombre"]
            if b["hi"][2] < -.01 or name.startswith(("cubierta","rodillo_fuera","piscina_")):
                continue
            if name in ("muro_este","muro_oeste","muro_laberinto_antecamara_d"):
                for obj in estructura(b):
                    self.corte.append((name,obj))
                    mapping.AddActor(obj)
                for obj in estructura(b):
                    cam.AddActor(obj)
            else:
                for obj in estructura(b):
                    mapping.AddActor(obj)
                    cam.AddActor(obj)
        self.meshes=[]
        for link in self.m.escena["mallas_robot"]:
            parts=[]
            for s in link["piezas"]:
                reader=vtk.vtkSTLReader()
                reader.SetFileName(str((self.m.out/s["malla"]).resolve()))
                reader.Update()
                poly=reader.GetOutput()
                n=poly.GetNumberOfCells()
                if n>9000:
                    reduce=vtk.vtkQuadricDecimation()
                    reduce.SetInputData(poly)
                    reduce.SetTargetReduction(1-9000/n)
                    reduce.Update()
                    poly=reduce.GetOutput()
                o=actor(poly,s["color"])
                mapping.AddActor(o)
                parts.append(o)
            self.meshes.append(parts)
        shapes=json.loads((self.m.out/"superficies.json").read_text())
        colors=["#244aba","#306ddd","#2f91d6","#6fbdc9","#e1bd55","#ffda45"]
        for data,c,alpha in zip(shapes,colors,[.15,.19,.17,.17,.20,.27]):
            obj=surface(data["vertices"],data["caras"],c,alpha)
            obj.GetProperty().SetAmbient(.76)
            mapping.AddActor(obj)
        for r in self.scene:
            r.SetUseDepthPeeling(True)
            r.SetMaximumNumberOfPeels(16)
            r.SetOcclusionRatio(.14)
        self.window.SetAlphaBitPlanes(1)
        self.capture=vtk.vtkWindowToImageFilter()
        self.capture.SetInput(self.window)
        self.capture.ReadFrontBufferOff()
        self.capture.ShouldRerenderOff()
        eventos=json.loads((self.m.out/"misiones_m12.json").read_text())["casos"]["comercial_analogos"]["eventos"]
        self.eventos={label:next(e["t_s"] for e in eventos if e["evento"]==k)
             for label,k in (("Laberinto","llegada_reconocimiento"),("Aproximación","llegada_aproximacion"),
                            ("Inspección","llegada_inspeccion"),("Confirmación","inspeccion_bastidor"))}
        self.plano=Plano(self.m)

    def render(self,t):
        base=self.m.pose(t)
        for mesh,mat in zip(self.meshes,self.m.cuerpos(t)):
            matrix=vtk.vtkMatrix4x4()
            for i in range(3):
                for j in range(4):
                    matrix.SetElement(i,j,float(mat[i,j]))
            for o in mesh:
                o.SetUserMatrix(matrix)
        x,y,yaw=base
        e=self.eventos
        zoom=np.clip((t-e["Aproximación"]+11)/11,0,1)*np.clip((e["Confirmación"]+13-t)/12,0,1)
        a=self.scene[0].GetActiveCamera()
        a.ParallelProjectionOn()
        a.SetParallelScale((1-zoom)*9.55+zoom*3.15)
        eye=(1-zoom)*np.array([18.,-15.,23.])+zoom*np.array([11.0,3.8,7.3])
        focus=(1-zoom)*np.array([6.10,4.95,.3])+zoom*np.array([x-.75,y+.18,.75])
        for name,obj in self.corte:
            op=.4 if name=="muro_oeste" else float(1-zoom*.91)
            obj.GetProperty().SetOpacity(op)
        projection(self.scene[0],eye,focus,(0,0,1))
        loc,dir,up=self.m.camara_en(base)
        self.scene[1].GetActiveCamera().SetViewAngle(45.8)
        projection(self.scene[1],loc,loc+dir,up)
        self.scene[1].GetActiveCamera().SetClippingRange(.075,22)
        self.window.Render()
        self.capture.Modified()
        self.capture.Update()
        raw=vtk_to_numpy(self.capture.GetOutput().GetPointData().GetScalars())
        scene=Image.fromarray(raw.reshape(H,W,3)[::-1],"RGB")
        canvas=Image.new("RGB",(W,H),"#f4f7f8")
        for i in (1,3):
            b=PANELS[i]
            canvas.paste(scene.crop(b),b[:2])
        sensor_rgb=scene.crop(PANELS[3]).resize((128,72),Image.BILINEAR)
        self.plano.dibujar(canvas,t,base)
        detecciones,nearest=self.lidar_panel(canvas,base)
        self.rotulos(canvas,t,nearest,detecciones)
        return canvas,np.asarray(sensor_rgb)

    def lidar_panel(self, im, base):
        x,y,X,Y=PANELS[2]
        panel=ImageDraw.Draw(im)
        panel.rectangle((x,y,X,Y),fill="#ffffff",outline="#cedbe0")
        c=np.array([x+205,Y-43])
        factor=47.0
        for q in (1,2,3,4):
            r=factor*q
            panel.arc((c[0]-r,c[1]-r,c[0]+r,c[1]+r),195,345,fill="#bdcdd4",width=1)
            panel.text((c[0]+r*.89,c[1]-r*.39),f"{q} m",font=MICRO,fill=SUB)
        _,_,dist,names=self.m.lidar_en(base)
        nx=np.isfinite(dist)
        for i,d in enumerate(dist):
            angle=self.m.angulos[i]
            v=c+factor*min(d,4)*np.array([np.sin(angle),-np.cos(angle)])
            match=names[i]=="bastidor_transferencia" and nx[i]
            if nx[i]:
                color="#bb7135" if match else "#177d8c"
                panel.ellipse((*tuple(v-2),*tuple(v+2)),fill=color)
                if i%4==0:
                    panel.line((tuple(c),tuple(v)),fill="#dbe9ed",width=1)
            else:
                if i%10==0:
                    panel.line((tuple(c),tuple(v)),fill="#e6edef",width=1)
        panel.polygon([tuple(c+[0,-8]),tuple(c+[7,6]),tuple(c+[-7,6])],fill=INK)
        n=sum(nx)
        q=np.min(dist[nx]) if n else np.nan
        panel.text((x+426,y+45),f"{n} retornos",font=LABEL,fill=INK)
        panel.text((x+426,y+80),f"Mínimo {q:.2f} m" if n else "Sin eco",font=SMALL,fill=SUB)
        panel.text((x+426,y+120),"Bastidor",font=SMALL,fill="#925724")
        panel.text((x+426,y+147),"Obstáculos",font=SMALL,fill=TEAL)
        return n,q

    def rotulos(self,im,t,nearest,n):
        d=ImageDraw.Draw(im)
        d.text((28,19),"AETHER   /   Inspección del transferidor",font=TITLE,fill=INK)
        d.text((1250,34),f"{t:06.2f} / {self.m.total:.2f} s   ·   Reproducción ×4",font=SMALL,fill=SUB,anchor="ra")
        for i,title in enumerate(("Planta y tasa de dosis","Vista 3D y campo","LiDAR geométrico","Cámara virtual")):
            x,y,_,_=PANELS[i]
            d.text((x,y-27),title,font=LABEL,fill=INK)
        phase=stage(t,self.eventos)
        _,v,w,dose=self.m.estado(t)
        d.line((28,758,1252,758),fill="#a7bcc6")
        d.text((28,769),phase,font=LABEL,fill=TEAL)
        d.text((1250,773),f"v {v:.2f} m/s   |   ω {w:.2f} rad/s   |   2 kg en estiba   |   {dose:.2f} Gy(Si), máximo virtual",
               font=SMALL,fill=INK,anchor="ra")
        x,y,X,Y=PANELS[3]
        cx,cy=(x+X)//2,(y+Y)//2
        d.line((cx-10,cy,cx+10,cy),fill="white",width=1)
        d.line((cx,cy-10,cx,cy+10),fill="white",width=1)


class Plano:
    def __init__(self,m):
        x,y,X,Y=PANELS[0]
        self.size=(X-x,Y-y)
        self.static=Image.new("RGB",self.size,"#ffffff")
        d=ImageDraw.Draw(self.static)
        self.x0,self.y0=-2.65,-3
        self.escala=18.
        self.off=np.array([75,10])
        with np.load(m.out/"campo_visual.npz") as f:
            pos=np.argmin(abs(f["z_m"]-.81))
            field=f["log_visual"][:,:,pos].T[::-1]
            from matplotlib.colors import LinearSegmentedColormap
            palette=m.escena["recinto"]["paleta_campo"]
            cm=LinearSegmentedColormap.from_list("gamma",palette)
            color=cm(np.clip((np.nan_to_num(field,nan=-8)+2.3)/7.4,0,1))
            color[...,3]=np.isfinite(field)*.78
            a=Image.fromarray(np.uint8(color*255),"RGBA")
            a=a.resize((int(11.70*self.escala),int(10.80*self.escala)),Image.BILINEAR)
            pt=self.p(0,10.80)
            self.static.paste(a,pt,a)
        for b in m.escena["elevado"]:
            if b["lo"][2] > 1.60 or b["hi"][2] < .01 or b["nombre"].startswith((
                    "cubierta","caja_producto","monorriel_","rodillo_fuera","poste","baranda","guia",
                    "piscina_","borde","impulsion","extraccion","portafuente")):
                continue
            if not b["nombre"].startswith(("muro","barrera","plataforma","agua","soporte","bastidor","rodillos")):
                continue
            p=b.get("perfil",rectangulo(b["lo"],b["hi"]))
            color=b["color"] if not b["nombre"].startswith("muro") else "#b3c2c9"
            d.polygon([self.p(*xy) for xy in p],fill=color,outline="#5b717d")
        self.route=m.v[:,:2]
        p=[self.p(*q) for q in self.route[::10]]
        d.line(p,fill="#173d50",width=2)
        d.text((439,33),"N",font=LABEL,fill=INK)
        d.polygon([(451,57),(444,73),(458,73)],fill=INK)
        for i in range(132):
            c=cm(i/131)
            d.line((424+i,103,424+i,113),fill=tuple(int(k*255) for k in c[:3]))
        d.text((424,119),"0,005",font=MICRO,fill=INK)
        d.text((516,119),"126 000",font=MICRO,fill=INK)
        d.text((424,142),"Gy/h en silicio",font=SMALL,fill=INK)
        d.text((424,168),"Plano a z = 0,81 m",font=MICRO,fill=SUB)
        d.line((424,232,424+5*self.escala,232),fill=INK,width=3)
        d.text((424,242),"5 m",font=MICRO,fill=INK)
        self.m=m

    def p(self,x,y):
        u,v=self.off+[self.escala*(x-self.x0),self.escala*(13.6-y)]
        return round(u),round(v)

    def dibujar(self,canvas,t,base):
        im=self.static.copy()
        d=ImageDraw.Draw(im)
        x,y,yaw=base
        u,v=self.p(*base[:2])
        dx,dy=np.cos(yaw),-np.sin(yaw)
        d.ellipse((u-7,v-7,u+7,v+7),fill="#f0ac62",outline="white",width=2)
        d.line((u,v,u+10*dx,v+10*dy),fill="#14303a",width=2)
        j=np.searchsorted(self.m.times,t)
        if j>5:
            d.line([self.p(*q) for q in self.route[max(0,j-180):j:4]],fill="#dc8a47",width=3)
        canvas.paste(im,PANELS[0][:2])


def main(out,piloto):
    m=MisionVista(out)
    vis=VisorVideo(m)
    fps,scale=12,4
    times=np.linspace(0,m.total,round(m.total*fps/scale)+1)
    if piloto:
        times=np.r_[0,40,76,84,150]
    nombre="mision_aether_m12.mp4" if not piloto else "piloto_video.mp4"
    ff=subprocess.Popen(["ffmpeg","-hide_banner","-loglevel","error","-y","-f","rawvideo",
                 "-pix_fmt","rgb24","-s",f"{W}x{H}","-r",str(fps),"-i","-","-c:v","libx264",
                 "-threads","2","-preset","fast","-crf","19","-vf","fps=24",
                 "-pix_fmt","yuv420p","-movflags","+faststart",str(out/nombre)],stdin=subprocess.PIPE)
    try:
        capture=min(range(len(times)),key=lambda i:abs(times[i]-84.6))
        rgb=[]
        for i,t in enumerate(times):
            image,sensor_rgb=vis.render(float(t))
            ff.stdin.write(image.tobytes())
            rgb.append(sensor_rgb)
            if i==capture:
                image.save(out/("piloto.png" if piloto else "sincronizacion_m12.png"))
            if i%60==0:
                print(i,len(times),flush=True)
    finally:
        ff.stdin.close()
    if ff.wait():
        raise RuntimeError("Falló FFmpeg.")
    if not piloto:
        m.exportar_sensores()
        np.savez_compressed(out/"camara_m12.npz",tiempos_s=times,rgb=rgb)
        (out/"video_m12.json").write_text(json.dumps({
            "duracion_simulada_s":m.total,"cuadros_originales":len(times),"frecuencia_video_hz":24,
            "frecuencia_sensores_hz":10,"resolucion":[W,H],"aceleracion":scale,
            "visor_3d":"VTK, geometría de SDF y mallas URDF","rgb":"escena virtual del marco de cámara",
        },indent=2,ensure_ascii=False)+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("salida",type=Path)
    parser.add_argument("--piloto",action="store_true")
    args=parser.parse_args()
    main(args.salida.resolve(),args.piloto)
