"""Puente ROS 2 Jazzy del núcleo C ejecutado en el banco Simulink."""
from ctypes import CDLL, POINTER, c_double
from functools import partial
import math
import os
from time import monotonic

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, JointState, LaserScan
from std_msgs.msg import Bool, UInt8
from tf2_ros import TransformBroadcaster
from .planificador import buscar, inflar


def profundidad_central(msg):
    """Percentil bajo de profundidades válidas, respetando padding y endianness."""
    if msg.encoding not in ("16UC1","32FC1") or msg.height<4 or msg.width<4:
        return None
    tam=2 if msg.encoding=="16UC1" else 4
    if msg.step<msg.width*tam or len(msg.data)<msg.height*msg.step:
        return None
    orden=">" if msg.is_bigendian else "<"
    matriz=np.ndarray((msg.height,msg.width),dtype=orden+("u2" if tam==2 else "f4"),
                      buffer=bytes(msg.data),strides=(msg.step,tam))
    centro=matriz[msg.height//4:3*msg.height//4,max(0,2*msg.width//5):3*msg.width//5]
    centro=centro.astype(float)*(0.001 if tam==2 else 1)
    ok=np.isfinite(centro)&(centro>=.12)&(centro<=15)
    if np.count_nonzero(ok)<max(10,centro.size//10):
        return None
    return float(np.quantile(centro[ok],.10))


class Navegacion(Node):
    def __init__(self):
        super().__init__("aether_navegacion_e02")
        loc=self.declare_parameter("biblioteca",os.getenv("AETHER_NAV_LIB","")).value
        if not loc:
            raise RuntimeError("Falta la biblioteca nativa en el parámetro biblioteca.")
        self.nucleo=CDLL(loc).aether_nav
        self.nucleo.argtypes=[POINTER(c_double)]*3
        self.nucleo.restype=None
        self.estado=(c_double*8)(0,0,0,0,0,1,0,0)
        self.medidas={}
        self.estado_seco={}
        self.meta=(math.nan,math.nan)
        self.mapa=None
        self.ruta=[]
        self.replanificar=False
        self.usa_mapa=self.declare_parameter("usar_mapa_odom",False).value
        self.rearme=False
        self.anterior=monotonic()
        for tipo, canal, funcion in (
            (LaserScan,"scan",self.scan),(Image,"camera/stereo/depth",self.depth),
            (Imu,"camera/imu",self.imu),(JointState,"aether/orugas/feedback",self.encoders),
            (JointState,"aether/brazo/feedback",self.brazo),
        ):
            self.create_subscription(tipo,canal,funcion,qos_profile_sensor_data)
        for canal in ("pestillo","autorizacion","rearme"):
            self.create_subscription(Bool,f"aether/{canal}",partial(self.booleano,canal),10)
        self.create_subscription(PoseStamped,"aether/meta",self.destino,10)
        if self.usa_mapa:
            self.create_subscription(OccupancyGrid,"aether/mapa_odom",self.mapa_nuevo,10)
            self.create_timer(.5,self.planificar)
        self.path_pub=self.create_publisher(Path,"aether/ruta",10)
        self.cmd=self.create_publisher(Twist,"aether/cmd_vel_guarded",10)
        self.orden=self.create_publisher(JointState,"aether/orugas/consigna_rad_s",10)
        self.odom=self.create_publisher(Odometry,"aether/odom",10)
        self.status=self.create_publisher(UInt8,"aether/estado_navegacion",10)
        self.tf=TransformBroadcaster(self)
        self.create_timer(.02,self.paso)

    def guardar(self,n,valor):
        self.medidas[n]=(valor,monotonic())

    def scan(self,msg):
        r=np.asarray(msg.ranges)
        a=msg.angle_min+msg.angle_increment*np.arange(len(r))
        # +infinito corresponde a un haz sin retorno en rango.
        r=np.where(np.isposinf(r),msg.range_max,r)
        ok=(np.abs(a)<=math.radians(23))&np.isfinite(r)&(r>=msg.range_min)&(r<=msg.range_max)
        if np.count_nonzero(ok)>=5:
            self.guardar("lidar",float(r[ok].min()))

    def depth(self,msg):
        d=profundidad_central(msg)
        if d is not None:
            self.guardar("profundidad",d)

    def imu(self,msg):
        z=msg.angular_velocity.z
        if math.isfinite(z):
            self.guardar("imu",z)

    def encoders(self,msg):
        indices={n:i for i,n in enumerate(msg.name)}
        if all(n in indices and indices[n]<len(msg.velocity) for n in ("og_i","og_d")):
            self.guardar("orugas",tuple(msg.velocity[indices[n]] for n in ("og_i","og_d")))

    def brazo(self,msg):
        indices={n:i for i,n in enumerate(msg.name)}
        nombres=[f"j{i}" for i in range(1,7)]
        estiba=(0,2.2514747351,-2.9146998508,0,-.9075712110,0)
        ok=all(n in indices and indices[n]<len(msg.position)
               and abs(msg.position[indices[n]]-q)<.035 for n,q in zip(nombres,estiba))
        self.estado_seco["estiba"]=(ok,monotonic())

    def booleano(self,n,msg):
        if n=="rearme":
            self.rearme=bool(msg.data)
        else:
            self.estado_seco[n]=(bool(msg.data),monotonic())

    def destino(self,msg):
        if msg.header.frame_id in ("odom","aether_odom"):
            self.meta=(msg.pose.position.x,msg.pose.position.y)
            self.replanificar=True

    def mapa_nuevo(self,msg):
        q=msg.info.origin.orientation
        if (msg.header.frame_id not in ("odom","aether_odom") or msg.info.resolution<=0
                or max(abs(q.x),abs(q.y),abs(q.z))>1e-3):
            return
        if len(msg.data)!=msg.info.width*msg.info.height:
            return
        a=np.asarray(msg.data).reshape(msg.info.height,msg.info.width)
        self.mapa=(inflar(a,msg.info.resolution),msg.info.resolution,
                   msg.info.origin.position.x,msg.info.origin.position.y)
        self.replanificar=True

    def planificar(self):
        if not self.replanificar or self.mapa is None or not all(map(math.isfinite,self.meta)):
            return
        self.replanificar=False
        a,res,x,y=self.mapa
        celda=lambda p:(math.floor((p[0]-x)/res),math.floor((p[1]-y)/res))
        ruta=buscar(a,celda(self.estado[:2]),celda(self.meta))
        self.ruta=[(x+(i+.5)*res,y+(j+.5)*res) for i,j in ruta[1:]]
        if ruta:
            self.ruta.append(self.meta)
        camino=Path()
        camino.header.frame_id="odom"; camino.header.stamp=self.get_clock().now().to_msg()
        for rx,ry in self.ruta:
            q=PoseStamped(); q.header=camino.header
            q.pose.position.x=rx; q.pose.position.y=ry; q.pose.orientation.w=1.0
            camino.poses.append(q)
        self.path_pub.publish(camino)

    def paso(self):
        ahora=monotonic()
        def lectura(n,por_defecto):
            v,t=self.medidas.get(n,(por_defecto,-math.inf))
            return v,ahora-t
        def contacto(n):
            v,t=self.estado_seco.get(n,(False,-math.inf))
            return v and ahora-t<=.20
        (oi,od),te=lectura("orugas",(0,0))
        wz,ti=lectura("imu",0)
        dl,tl=lectura("lidar",0)
        dc,tc=lectura("profundidad",0)
        meta=self.meta
        if self.usa_mapa:
            while len(self.ruta)>1 and math.dist(self.estado[:2],self.ruta[0])<=.043:
                self.ruta.pop(0)
            meta=self.ruta[0] if self.ruta else (math.nan,math.nan)
        entrada=(c_double*16)(ahora-self.anterior,oi,od,wz,dl,dc,tl,tc,ti,te,*meta,
                              contacto("estiba"),contacto("pestillo"),contacto("autorizacion"),self.rearme)
        y=(c_double*10)()
        self.nucleo(self.estado,entrada,y)
        self.estado=(c_double*8)(*y[:8])
        self.anterior=ahora
        self.rearme=False
        t=self.get_clock().now().to_msg()
        c=Twist(); c.linear.x=y[3]; c.angular.z=y[4]
        self.cmd.publish(c)
        orden=JointState(); orden.header.stamp=t; orden.name=["og_i","og_d"]
        r=.05753207899349695; b=.348
        orden.velocity=[(y[3]-b*y[4]/2)/r,(y[3]+b*y[4]/2)/r]
        self.orden.publish(orden)
        odom=Odometry(); odom.header.stamp=t; odom.header.frame_id="odom"; odom.child_frame_id="base_link"
        odom.pose.pose.position.x=y[0]; odom.pose.pose.position.y=y[1]
        odom.pose.pose.orientation.z=math.sin(y[2]/2); odom.pose.pose.orientation.w=math.cos(y[2]/2)
        odom.twist.twist.linear.x=y[6]; odom.twist.twist.angular.z=y[7]
        self.odom.publish(odom)
        transform=TransformStamped()
        transform.header=odom.header; transform.child_frame_id=odom.child_frame_id
        transform.transform.translation.x=y[0]; transform.transform.translation.y=y[1]
        transform.transform.rotation=odom.pose.pose.orientation
        self.tf.sendTransform(transform)
        modo=UInt8(); modo.data=int(y[8]); self.status.publish(modo)


def main():
    rclpy.init()
    nodo=None
    try:
        nodo=Navegacion()
        rclpy.spin(nodo)
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
