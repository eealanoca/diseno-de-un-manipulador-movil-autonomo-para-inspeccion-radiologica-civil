"""Interfaz entre el supervisor de aplicación y la E/S USB CDC de Teensy."""
import os
import termios
from time import monotonic

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, UInt8


def estado_de_linea(linea):
    try:
        v=linea.decode("ascii").strip().split(",")
    except UnicodeDecodeError:
        return None
    if len(v)==6 and v[0]=="E02" and all(x in ("0","1") for x in v[1:]):
        return tuple(x=="1" for x in v[1:])
    return None


class PuenteIO(Node):
    def __init__(self):
        super().__init__("aether_io_e02")
        dispositivo=self.declare_parameter("serial_device","").value
        self.solo_seguro=self.declare_parameter("solo_seguro",False).value
        if not dispositivo:
            raise RuntimeError("Configure serial_device con la identidad USB de Teensy.")
        self.fd=os.open(dispositivo,os.O_NOCTTY|os.O_NONBLOCK|os.O_RDWR)
        try:
            a=termios.tcgetattr(self.fd)
            a[0]=a[1]=a[3]=0
            a[2]=termios.CS8|termios.CLOCAL|termios.CREAD
            a[4]=a[5]=termios.B115200
            a[6][termios.VMIN]=a[6][termios.VTIME]=0
            termios.tcsetattr(self.fd,termios.TCSANOW,a)
        except Exception:
            os.close(self.fd)
            raise
        self.buff=b""
        self.orden=0
        self.t_orden=self.t_rx=-float("inf")
        self.ultimo=(False,)*5
        self.out=[self.create_publisher(Bool,f"aether/{k}",10)
                  for k in ("cadena_io","estiba_io","pestillo","permiso_orugas","permiso_brazo")]
        self.enlace=self.create_publisher(Bool,"aether/enlace_io",10)
        if not self.solo_seguro:
            self.create_subscription(UInt8,"aether/orden_modo",self.recibir,10)
        self.create_timer(.02,self.paso)

    def recibir(self,msg):
        self.orden=msg.data if 0<=msg.data<=3 else 0
        self.t_orden=monotonic()

    def paso(self):
        t=monotonic()
        try:
            orden=self.orden if not self.solo_seguro and t-self.t_orden<=.05 else 0
            os.write(self.fd,b"STAD"[orden:orden+1]+b"\n")
            try:
                recibidos=os.read(self.fd,512)
            except BlockingIOError:
                recibidos=b""
            self.buff+=recibidos
            while b"\n" in self.buff:
                linea,self.buff=self.buff.split(b"\n",1)
                v=estado_de_linea(linea)
                if v is not None:
                    self.ultimo=v; self.t_rx=t
            if len(self.buff)>256:
                self.buff=b""
        except OSError:
            self.t_rx=-float("inf")
        enlace=t-self.t_rx<=.07
        self.enlace.publish(Bool(data=enlace))
        datos=self.ultimo if enlace else (False,)*5
        for pub,v in zip(self.out,datos):
            msg=Bool(); msg.data=v
            pub.publish(msg)

    def destroy_node(self):
        os.close(self.fd)
        super().destroy_node()


def main():
    rclpy.init()
    n=None
    try:
        n=PuenteIO()
        rclpy.spin(n)
    finally:
        if n is not None:
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
