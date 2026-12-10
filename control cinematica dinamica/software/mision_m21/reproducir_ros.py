"""Vuelve a publicar las nubes nativas guardadas para inspeccionarlas en RViz2."""

import argparse
from array import array
import json
from math import cos, sin
from pathlib import Path
import re
import time

from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from cajas_render import cajas_en_base
from nube import ImagenRango, color_rango
from nube_bin import leer_paquetes
from superficie import SuperficieLidar


PREFIJO = "/aether/m21/reproduccion"
MARCO_OPTICO = "lidar_profundidad_optico"


def nube_ros(sello, datos, marco, columnas, capas):
    mensaje = PointCloud2()
    mensaje.header.stamp.sec, mensaje.header.stamp.nanosec = divmod(sello, 1_000_000_000)
    mensaje.header.frame_id = marco
    mensaje.height, mensaje.width = capas, columnas
    mensaje.fields = [
        PointField(name=eje, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, eje in enumerate("xyz")
    ]
    mensaje.point_step = 12
    mensaje.row_step = mensaje.point_step * mensaje.width
    mensaje.data = array("B", datos)
    mensaje.is_bigendian = False
    mensaje.is_dense = False
    return mensaje


def publicar_montaje(nodo, marco, extrinseca):
    tf = TransformStamped()
    tf.header.frame_id = "base_link"
    tf.child_frame_id = marco
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = extrinseca[:3]
    r, p, y = [angulo / 2 for angulo in extrinseca[3:]]
    cr, sr, cp, sp, cy, sy = cos(r), sin(r), cos(p), sin(p), cos(y), sin(y)
    q = tf.transform.rotation
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    q.w = cr * cp * cy + sr * sp * sy
    emisor = StaticTransformBroadcaster(nodo)
    optico = TransformStamped()
    optico.header.frame_id = marco
    optico.child_frame_id = MARCO_OPTICO
    rot = optico.transform.rotation
    rot.x, rot.y, rot.z, rot.w = -.5, .5, -.5, .5
    emisor.sendTransform([tf, optico])


def imagen_ros(sello, raster, codificacion, bytes_por_pixel, marco=MARCO_OPTICO):
    imagen = Image()
    imagen.header.stamp = sello
    imagen.header.frame_id = marco
    imagen.height, imagen.width = raster.shape[:2]
    imagen.encoding = codificacion
    imagen.is_bigendian = False
    imagen.step = imagen.width * bytes_por_pixel
    imagen.data = array("B", raster.tobytes())
    return imagen


def intrinsecos(proyector, sello):
    info = CameraInfo()
    info.header.stamp = sello
    info.header.frame_id = MARCO_OPTICO
    info.height, info.width = proyector.alto, proyector.ancho
    f, u, v = proyector.focal, proyector.cx, proyector.cy
    info.distortion_model = "plumb_bob"
    info.d = [0.] * 5
    info.k = [f, 0., u, 0., f, v, 0., 0., 1.]
    info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    info.p = [f, 0., u, 0., 0., f, v, 0., 0., 0., 1., 0.]
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("caso", type=Path)
    parser.add_argument("--velocidad", type=float, default=1.0, help="Factor de reproducción")
    args = parser.parse_args()
    if not 0 < args.velocidad <= 10:
        parser.error("La velocidad de reproducción debe quedar entre 0 y 10.")
    info = (args.caso / "formato_ros.txt").read_text(encoding="utf-8")
    marco = re.search(r"^frame_id: (\S+)$", info, re.MULTILINE).group(1)
    columnas, capas = map(int, re.search(r"dimensiones: (\d+) x (\d+)", info).groups())
    config = json.loads((args.caso / "parametros.json").read_text(encoding="utf-8"))
    archivo_cajas = args.caso / "cajas_3d.json"
    cajas_por_sello, poses = {}, None
    if archivo_cajas.is_file():
        datos_cajas = json.loads(archivo_cajas.read_text(encoding="utf-8"))
        cajas_por_sello = {
            round(t * 1e9): cajas
            for t, cajas in zip(datos_cajas["tiempos_s"], datos_cajas["cuadros"], strict=True)
        }
        poses = np.loadtxt(args.caso / "poses_gazebo.csv", delimiter=",", skiprows=1)
    rclpy.init()
    nodo = rclpy.create_node("reproduccion_lidar_m21")
    proyector = ImagenRango(config, 562, 282)
    superficie = SuperficieLidar(config, 562, 282)
    pub_nube = nodo.create_publisher(PointCloud2, PREFIJO + "/points", qos_profile_sensor_data)
    pub_metros = nodo.create_publisher(Image, PREFIJO + "/rango", qos_profile_sensor_data)
    pub_color = nodo.create_publisher(Image, PREFIJO + "/imagen_profundidad", qos_profile_sensor_data)
    pub_entorno = nodo.create_publisher(Image, PREFIJO + "/entorno_3d", qos_profile_sensor_data)
    pub_camara = nodo.create_publisher(CameraInfo, PREFIJO + "/camera_info", qos_profile_sensor_data)
    try:
        publicar_montaje(nodo, marco, config["extrinseca_xyz_rpy"])
        nodo.get_logger().info(f"Nube {columnas} × {capas} e imagen de profundidad en {PREFIJO}")
        origen_real = time.monotonic() + 1.0
        origen_ros = None
        for sello, datos in leer_paquetes(args.caso / "barridos_ros_xyz.bin", columnas, capas):
            if origen_ros is None:
                origen_ros = sello
            plazo = origen_real + (sello - origen_ros) * 1.e-9 / args.velocidad
            time.sleep(max(0, plazo - time.monotonic()))
            nube = nube_ros(sello, datos, marco, columnas, capas)
            xyz = np.frombuffer(datos, dtype="<f4").reshape(capas, columnas, 3)
            rango, _ = proyector.proyectar(xyz)
            hora = nube.header.stamp
            pub_nube.publish(nube)
            pub_metros.publish(imagen_ros(hora, rango, "32FC1", 4))
            pub_color.publish(imagen_ros(hora, color_rango(rango), "rgb8", 3))
            cajas = cajas_por_sello.get(sello, ())
            pose = [np.interp(sello * 1e-9, poses[:, 0], eje) for eje in poses[:, 1:].T] if cajas else ()
            escena, _ = superficie.render(xyz, cajas=cajas_en_base(cajas, pose))
            pub_entorno.publish(imagen_ros(hora, np.asarray(escena), "rgb8", 3, marco))
            pub_camara.publish(intrinsecos(proyector, hora))
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
