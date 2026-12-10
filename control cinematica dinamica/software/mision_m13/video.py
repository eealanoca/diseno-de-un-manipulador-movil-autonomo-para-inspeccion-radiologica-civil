"""Monta las capturas del servidor Gazebo con sus sellos y barridos nativos."""
import argparse
import csv
from pathlib import Path
import subprocess

from matplotlib import colormaps
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.interpolate import RegularGridInterpolator

FONT=Path("/usr/share/fonts/truetype/msttcorefonts")
FOREGROUND="#152732"
SUBTLE="#4d6574"
ACCENT="#f0bf58"
W,H=1592,1160
PHASE={1:"Tránsito de ida",2:"Orientación al bastidor",3:"Alineación visual",
       4:"Inspección confirmada",5:"Regreso a la base",8:"Misión terminada",
       9:"Paro por LiDAR",10:"Paro por falta de referencia visual",11:"Horizonte alcanzado"}


def font(size, bold=False):
    return ImageFont.truetype(str(FONT/("timesbd.ttf" if bold else "Times_New_Roman.ttf")),size)


def dec(valor,digitos=2):
    return f"{valor:.{digitos}f}".replace(".",",")


def log(path):
    with path.open(newline="") as f:
        return {k:np.array([float(row[k]) for row in rows]) for k in rows[0]} if (rows:=list(csv.DictReader(f))) else {}


def capa(campo, dimensions=(600,420)):
    """Proyecta la capa a 0,80 m en la cámara cenital calibrada del mundo."""
    cw,ch=dimensions
    zz=.80
    k=(40.-zz)*2*np.tan(.50/2)/cw
    x=7.10+(np.arange(cw)+.5-cw/2)*k
    y=6.70-(np.arange(ch)+.5-ch/2)*k
    xx,yy=np.meshgrid(x,y)
    with np.load(campo) as a:
        grid=RegularGridInterpolator([a[k] for k in ("x_m","y_m","z_m")],a["log_visual"],
                                    bounds_error=False,fill_value=np.nan)
        data=grid((xx,yy,np.full_like(xx,zz)))
    visible=np.isfinite(data)
    scale=np.clip(np.nan_to_num((data-1.0)/3.0),0,1)
    colors=colormaps["cividis"](scale)
    colors[:,:,3]=np.where(visible,.35+.18*scale,0)
    return Image.fromarray(np.uint8(colors*255),"RGBA")


def proyectar(x,y,forma,z=.04):
    w,h=forma
    k=(40-z)*2*np.tan(.50/2)/w
    return w/2+(x-7.10)/k,h/2-(y-6.70)/k


def planta(png, campo, datos, i):
    pic=Image.open(png).convert("RGBA")
    pic=Image.alpha_composite(pic,campo)
    d=ImageDraw.Draw(pic)
    line=np.column_stack(proyectar(datos["x_m"][:i+1],datos["y_m"][:i+1],pic.size))
    if len(line)>1:
        puntos=[tuple(f) for f in line]
        d.line(puntos,fill="#1e3842",width=5,joint="curve")
        d.line(puntos,fill=ACCENT,width=2,joint="curve")
    x,y=proyectar(datos["x_m"][i],datos["y_m"][i],pic.size)
    d.ellipse((x-5,y-5,x+5,y+5),fill="#b94520",outline="#fff",width=1)
    d.rectangle((13,12,191,72),fill="#f8faf8")
    d.text((23,15),"Tasa en silicio · log10",font=font(15,True),fill=FOREGROUND)
    for j in range(127):
        c=colormaps["cividis"](j/126)
        d.line((24+j,37,24+j,46),fill=tuple(int(v*255) for v in c[:3]))
    d.text((24,49),"10",font=font(13),fill=FOREGROUND)
    d.text((101,49),"10 000 Gy/h",font=font(13),fill=FOREGROUND)
    return pic.convert("RGB")


def grafica_lidar(scan, datos, i, forma):
    pic=Image.new("RGB",forma,"#f4f7f8")
    d=ImageDraw.Draw(pic)
    x,y=forma[0]*.50,forma[1]*.90
    escala=forma[1]*.197
    for r in (1,2,3,4):
        q=r*escala
        d.arc((x-q,y-q,x+q,y+q),195,345,fill="#aabdc5",width=2)
        d.text((x+7,y-q-21),f"{r} m",font=font(17),fill=SUBTLE)
    theta=np.linspace(-np.deg2rad(75),np.deg2rad(75),91)
    for j,(r,a) in enumerate(zip(scan,theta)):
        if np.isfinite(r) and .04<=r<4:
            px=x-r*np.sin(a)*escala
            py=y-r*np.cos(a)*escala
            c=("#bf6a27" if 39<=j<=53 else "#2d6d89")
            d.ellipse((px-2.5,py-2.5,px+2.5,py+2.5),fill=c)
    d.polygon(((x,y-16),(x-10,y+5),(x+10,y+5)),fill=FOREGROUND)
    d.text((21,17),f'{dec(datos["frente_m"][i])} m  |  sector frontal',font=font(25,True),fill=FOREGROUND)
    d.text((21,53),f'{dec(datos["t_lidar_s"][i])} s  |  sensor /scan',font=font(22),fill=SUBTLE)
    return pic


def tablero(datos, row, scans, cap, campo, apoyos=None):
    i=np.searchsorted(datos["t_s"],row["t_s"]+1e-6,side="right")-1
    j=int(row["numero"])
    v,t=datos["v_m_s"][i],row["t_s"]
    fase=PHASE.get(int(datos["fase"][i]),"Tránsito")
    lienzo=Image.new("RGB",(W,H),"#fbfcfc")
    d=ImageDraw.Draw(lienzo)
    d.text((32,20),"AETHER  |  Inspección del bastidor JS6300",font=font(38,True),fill=FOREGROUND)
    d.text((W-32,29),f"{dec(t)} s  ·  {dec(v)} m/s  ·  2,00 kg",font=font(26),fill=FOREGROUND,anchor="ra")
    d.line((32,75,W-32,75),fill="#8ca0ab",width=2)
    if apoyos is not None:
        altura=1000*(apoyos["z_m"][i]-apoyos["z_m"][0])
        normal=apoyos["normal_i_N"][i]+apoyos["normal_d_N"][i]
        fase+=f"  |  z relativo {dec(altura,3)} mm  ·  apoyo {dec(normal,1)} N"
    d.text((32,H-35),fase,font=font(22,True),fill=FOREGROUND)
    d.text((W-32,H-35),"Gazebo Harmonic  ·  ROS 2 Jazzy  ·  Simulink",font=font(22),fill=SUBTLE,anchor="ra")
    p1=planta(cap/f"planta_{j}.png",campo,datos,i)
    p2=Image.open(cap/f"perspectiva_{j}.png").convert("RGB")
    p3=grafica_lidar(scans[i,1:],datos,i,(744,420))
    p4=Image.open(cap/f"frontal_{j}.png").convert("RGB")
    fw=744
    paneles=[
        (32,91, "Planta con campo OpenMC",p1,(fw,500)),
        (816,91,"Vista 3D de Gazebo",p2,(fw,500)),
        (32,646,"LiDAR frontal de Gazebo",p3,(fw,420)),
        (816,646,"Cámara del robot",p4,(fw,420)),
    ]
    for x,y,titulo,pic,dims in paneles:
        d.text((x,y),titulo,font=font(27,True),fill=FOREGROUND)
        src=pic.resize(dims,getattr(Image, "Resampling", Image).LANCZOS)
        lienzo.paste(src,(x,y+35))
        d.rectangle((x,y+35,x+dims[0]-1,y+34+dims[1]),outline="#bcc8ce")
    d.text((830,1076),f'{dec(row["t_frontal_s"])} s  |  imagen RGB8 nativa',
           font=font(19),fill=SUBTLE)
    return lienzo


def make(out,campo):
    datos=log(out/"lazo_gazebo.csv")
    cap=out/"capturas"
    with (cap/"indice.csv").open(newline="") as f:
        rows=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    scans=np.loadtxt(out/"barridos.csv",delimiter=",")
    archivo=out/"contacto_orugas.csv"
    apoyos=log(archivo) if archivo.is_file() else None
    if apoyos is not None:
        np.testing.assert_allclose(apoyos["t_s"],datos["t_s"])
    clase=(datos["fase"]==4)
    t0=float(datos["t_s"][np.flatnonzero(clase)[0]]) if clase.any() else rows[-1]["t_s"]
    tomar=int(np.argmin([abs(r["t_s"]-t0+.45) for r in rows]))
    with Image.open(cap/f"planta_{int(rows[0]['numero'])}.png") as primera:
        campo_rgba=capa(campo,primera.size)
    video_tmp=out/".mision_tmp.mp4"
    cmd=["/usr/bin/ffmpeg","-loglevel","error","-y","-f","rawvideo","-pixel_format","rgb24",
         "-video_size",f"{W}x{H}","-framerate","5","-i","-","-vf","fps=25","-c:v","libx264",
         "-threads","3","-preset","veryfast","-crf","19","-pix_fmt","yuv420p","-movflags","+faststart",
         str(video_tmp)]
    proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
    for n,r in enumerate(rows):
        frame=tablero(datos,r,scans,cap,campo_rgba,apoyos)
        if n==tomar:
            still=out/".inspeccion_tmp.png"
            frame.save(still)
            still.replace(out/"inspeccion_gazebo.png")
        proc.stdin.write(frame.tobytes())
    proc.stdin.close()
    if proc.wait()!=0:
        raise RuntimeError("FFmpeg no completó la codificación")
    video_tmp.replace(out/"mision_js6300_lazo_cerrado.mp4")
    print(f"{len(rows)} capturas nativas; fotograma a {rows[tomar]['t_s']:.2f} s")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("salida",type=Path)
    p.add_argument("campo",type=Path)
    a=p.parse_args()
    make(a.salida,a.campo)
