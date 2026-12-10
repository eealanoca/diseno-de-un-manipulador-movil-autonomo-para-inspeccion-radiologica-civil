"""Mando supervisado local sobre el banco virtual. Los comandos se aplican al gemelo."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
from time import monotonic, sleep

import numpy as np

from telemetria import MisionVista


class Mando:
    MAX_V, MAX_W, VIGENCIA = .22, .60, .25

    def __init__(self, banco):
        self.banco = banco
        self.t = 0.
        self.pose = banco.pose(0)
        self.orden = np.zeros(2)
        self.real = np.zeros(2)
        self.ultimo = -np.inf
        self.modo = "pausa"
        self.emergencia = False
        self.motivo = "Espera de operador"
        self.estiba = True
        r = banco.escena["recinto"]
        self.limites = np.array(r["limites_m"])
        self.obstaculos = np.array([c["xmin_ymin_xmax_ymax_m"] for c in r["cajas"].values()
                                   if not c.get("voladizo",False)])
        self.constancia = 0.
        self.distancia = 0.

    def comando(self, datos, ahora):
        accion = datos.get("accion")
        if accion == "emergencia":
            self.emergencia = True
            self.modo = "pausa"
            self.motivo = "Paro de emergencia enclavado"
        elif accion == "rearmar":
            self.emergencia = False
            self.modo = "pausa"
            self.motivo = "Rearmado en pausa"
        elif accion == "manual":
            if not self.emergencia:
                self.modo = "manual"
                self.motivo = "Esperando pulsación mantenida"
        elif accion == "pausa":
            self.modo = "pausa"
            self.motivo = "Pausa del operador"
        elif accion == "reiniciar" and not self.emergencia:
            self.modo = "pausa"
            self.pose = self.banco.pose(0)
            self.t = self.constancia = self.distancia = 0.
            self.motivo = "Ensayo inicializado"
        elif accion == "autonomo" and not self.emergencia:
            p = self.banco.pose(self.t)
            da = abs(np.arctan2(np.sin(p[2]-self.pose[2]),np.cos(p[2]-self.pose[2])))
            if np.linalg.norm(p[:2]-self.pose[:2]) <= .045 and da <= .10:
                self.modo = "autonomo"
                self.motivo = "Misión automática"
            else:
                self.motivo = "Confirma el retorno a la referencia o reinicia"
        elif accion == "velocidad":
            if self.modo == "manual" and not self.emergencia:
                cmd = np.asarray([datos["v"],datos["w"]],dtype=float)
                if np.isfinite(cmd).all():
                    self.orden = np.clip(cmd,[-self.MAX_V,-self.MAX_W],[self.MAX_V,self.MAX_W])
                    self.ultimo = ahora
            return
        elif accion != "reiniciar":
            return
        self.orden[:] = 0.
        self.real[:] = 0.
        self.ultimo = -np.inf

    def holgura(self, xy):
        offset = np.maximum(0.,np.maximum(self.obstaculos[:,:2]-xy,xy-self.obstaculos[:,2:]))
        return min(float(np.linalg.norm(offset,axis=1).min()),
                   float(np.min(np.r_[xy,self.limites-xy])))-.3288646

    def paso(self, ahora, dt):
        old = self.pose.copy()
        self.real[:] = 0.
        if self.emergencia:
            return
        if self.modo == "autonomo":
            self.t = min(self.t+dt,self.banco.total)
            self.pose = self.banco.pose(self.t)
            _,v,w,_=self.banco.estado(self.t)
            self.real[:] = v,w
            if self.t >= self.banco.total:
                self.modo = "pausa"
                self.motivo = "Misión completada"
                self.real[:] = 0.
        elif self.modo == "manual":
            if ahora-self.ultimo > self.VIGENCIA:
                self.motivo = "Pulsación caducada. Base detenida"
                return
            if not self.estiba:
                self.motivo = "Estiba sin confirmar"
                return
            v,w = self.orden
            if v > 0:
                dist=self.banco.lidar_en(self.pose)[2]
                if np.min(dist[39:52]) < .28:
                    v=0.
            yaw=self.pose[2]+.5*w*dt
            candidato=self.pose+dt*np.array([v*np.cos(yaw),v*np.sin(yaw),w])
            if self.holgura(candidato[:2]) < .045:
                self.motivo = "Margen de colisión alcanzado"
                return
            self.real[:] = v,w
            self.pose = candidato
            self.motivo = "Control manual activo" if v or w else "Base detenida"
        self.distancia += np.linalg.norm(self.pose[:2]-old[:2])

    def estado(self):
        _,_,d,nombres=self.banco.lidar_en(self.pose)
        return {"modo":self.modo,"t_s":round(self.t,3),"pose":self.pose.tolist(),
                "v":self.real[0],"w":self.real[1],"estiba":self.estiba,
                "emergencia":self.emergencia,"motivo":self.motivo,"ruta_m":self.distancia,
                "margen_m":self.holgura(self.pose[:2]),"rangos":[float(q) if np.isfinite(q) else None for q in d],
                "bastidor":[i for i,k in enumerate(nombres) if k=="bastidor_transferencia" and np.isfinite(d[i])],
                "campo_dosis_replay_Gy":self.banco.estado(self.t)[-1]}


def servir(out, puerto):
    banco=MisionVista(out)
    control=Mando(banco)
    lock=threading.Lock()
    geometria={"cajas":[b for b in banco.escena["elevado"] if b["lo"][2]<1.52
               and b["hi"][2]>.01 and not b["nombre"].startswith(("guia","baranda","poste","borde","rodillo_fuera","monorriel_"))],
               "ruta":banco.v[::9,:2].tolist(),"angulos":banco.angulos.tolist(),"duracion_s":banco.total,
               "meta":banco.objetivo}
    html=Path(__file__).with_name("interfaz.html").read_bytes()

    class Recurso(BaseHTTPRequestHandler):
        def respuesta(self,status,body,typ="application/json; charset=utf-8"):
            if not isinstance(body,bytes):
                body=json.dumps(body,allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type",typ)
            self.send_header("Content-Length",str(len(body)))
            self.send_header("Cache-Control","no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path=="/":
                self.respuesta(200,html,"text/html; charset=utf-8")
            elif self.path=="/estado":
                with lock:
                    data=control.estado()
                self.respuesta(200,data)
            elif self.path=="/geometria":
                self.respuesta(200,geometria)
            elif self.path=="/mision.mp4":
                self.respuesta(200,(out/"mision_aether_m12.mp4").read_bytes(),"video/mp4")
            else:
                self.respuesta(404,{"error":"Recurso inexistente"})

        def do_POST(self):
            host=self.headers.get("Host")
            if self.path!="/mando" or host not in {f"127.0.0.1:{puerto}",f"localhost:{puerto}"} or (
                    self.headers.get("Origin") not in (None,"http://"+host)):
                self.respuesta(403,{"error":"Origen o recurso fuera del banco"})
                return
            try:
                n=int(self.headers.get("Content-Length",0))
                if n<1 or n>256:
                    raise ValueError()
                pedido=json.loads(self.rfile.read(n))
                if not isinstance(pedido,dict):
                    raise ValueError()
                with lock:
                    control.comando(pedido,monotonic())
            except (ValueError,TypeError,KeyError):
                self.respuesta(400,{"error":"Comando inválido"})
                return
            self.respuesta(200,{"ok":True})

        def log_message(self, *args):
            pass

    def reloj():
        prev=monotonic()
        while True:
            sleep(.025)
            actual=monotonic()
            with lock:
                control.paso(actual,min(.1,actual-prev))
            prev=actual

    server=ThreadingHTTPServer(("127.0.0.1",puerto),Recurso)
    threading.Thread(target=reloj,daemon=True).start()
    print(f"Mando de simulación en http://127.0.0.1:{puerto}",flush=True)
    with server:
        server.serve_forever()


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("salida",type=Path)
    p.add_argument("--puerto",type=int,default=8765)
    a=p.parse_args()
    servir(a.salida.resolve(),a.puerto)
