"""Empaqueta el reloj, la base, las juntas y los dos sensores para ROS 2."""
import argparse
from pathlib import Path

import numpy as np

from telemetria import MisionVista


def convertir(out,destino):
    banco=MisionVista(out)
    t,poses,scan,estado=banco.exportar_sensores()
    with np.load(out/"camara_m12.npz") as data:
        frames=data["rgb"]
        memory=data["tiempos_s"]
    n,h,w,c=frames.shape
    assert c==3 and memory[0]==0 and np.isclose(memory[-1],t[-1])
    n_frame,selected=np.unique(np.clip(np.searchsorted(t,memory),0,len(t)-1),return_index=True)
    q=np.array([[float(r[f"q{j}_rad"]) for j in range(1,7)] for r in banco.pose_reg]).T
    js=np.array([np.interp(t,banco.times,a) for a in q]).T
    with (destino/"traza.txt").open("w") as f:
        f.write(f"{len(t)} {len(n_frame)} {w} {h}\n")
        for k,ti in enumerate(t):
            cam=int(np.searchsorted(n_frame,k))
            frame=(cam if cam<len(n_frame) and n_frame[cam]==k else -1)
            r=np.nan_to_num(scan[k],posinf=-1)
            sello_rgb=memory[selected[cam]] if frame>=0 else -1
            f.write(" ".join(f"{x:.12g}" for x in [ti,*poses[k],*estado[k],frame,sello_rgb,*js[k],*r])+"\n")
    (destino/"images.rgb").write_bytes(frames[selected].tobytes())


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("salida",type=Path)
    p.add_argument("temporal",type=Path)
    a=p.parse_args()
    convertir(a.salida,a.temporal)
