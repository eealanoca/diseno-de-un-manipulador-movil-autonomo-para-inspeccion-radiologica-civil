"""Traza común, haces LiDAR y marco óptico del banco M12."""
import csv
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def tabla(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def sensor(urdf, name):
    origin = ET.parse(urdf).find(f"joint[@name='fijo_{name}_link']/origin")
    return tuple(np.fromstring(origin.get(k), sep=" ") for k in ("xyz", "rpy"))


def rectangulo(lo, hi):
    x, y = lo[:2]
    X, Y = hi[:2]
    return [[x, y], [X, y], [X, Y], [x, Y]]


class MisionVista:
    def __init__(self, out):
        self.out = out
        self.escena = json.loads((out / "escena_render.json").read_text())
        self.revision = self.escena["recinto"]["revision"].lower()
        self.pose_reg = tabla(out / "multibody.csv")
        self.ref = tabla(out / "comercial_analogos.csv")
        self.t_ref = np.array([float(r["t_s"]) for r in self.ref])
        self.times = np.array([float(r["t_s"]) for r in self.pose_reg])
        self.v = np.array([[float(r[k]) for k in ("x_m", "y_m", "yaw_rad")] for r in self.pose_reg])
        self.v[:, 2] = np.unwrap(self.v[:, 2])
        self.total = float(self.times[-1])
        self.objetivo = self.escena["inspeccion"]["objetivo_m"]
        urdf = out / f"aether_{self.revision}.urdf"
        self.lidar, _ = sensor(urdf, "lidar")
        self.camara, self.cam_rpy = sensor(urdf, "camera")
        self.angulos = np.deg2rad(np.linspace(-75, 75, 91))
        self.ray_max = 4.0
        self.tipos = []
        edges = []
        for b in self.escena["elevado"]:
            if not b["colision"] or not b["lo"][2] <= self.lidar[2] <= b["hi"][2]:
                continue
            p = np.asarray(b.get("perfil", rectangulo(b["lo"], b["hi"])))
            self.tipos.extend([b["nombre"]] * len(p))
            edges.extend(zip(p, np.roll(p, -1, axis=0)))
        self.edge = np.array(edges)
        raw = self.escena["frames"]
        t, i = np.unique([f["t"] for f in raw], return_index=True)
        self.t_frames = t
        self.m = np.array([raw[j]["m"] for j in i]).reshape(-1, 8, 3, 4)
        self.rot = [Slerp(t, Rotation.from_matrix(self.m[:, j, :, :3])) for j in range(8)]

    def pose(self, t):
        return np.array([np.interp(t, self.times, values) for values in self.v.T])

    def cuerpos(self, t):
        t = min(max(t, self.t_frames[0]), self.t_frames[-1])
        return [np.c_[rot(t).as_matrix(), [np.interp(t, self.t_frames, coord)
                     for coord in self.m[:, j, :, 3].T]] for j, rot in enumerate(self.rot)]

    def estado(self, t):
        i = max(0, np.searchsorted(self.t_ref, t, side="right") - 1)
        ref = self.ref[i]
        return ref["modo"], float(ref["v_m_s"]), float(ref["w_rad_s"]), max(
            float(v) * 1e-6 for k, v in ref.items() if k.startswith("dosis_"))

    def lidar_en(self, xy_yaw):
        x, y, yaw = xy_yaw
        rot = Rotation.from_euler("z", yaw)
        pos = rot.apply(self.lidar)[:2] + [x, y]
        ang = self.angulos + yaw
        rays = np.c_[np.cos(ang), np.sin(ang)]
        a = self.edge[:, 0] - pos
        s = self.edge[:, 1] - self.edge[:, 0]
        cross = lambda u, v: u[..., 0] * v[..., 1] - u[..., 1] * v[..., 0]
        det = cross(rays[:, None, :], s)
        with np.errstate(divide="ignore", invalid="ignore"):
            d = cross(a, s) / det
            u = cross(a, rays[:, None, :]) / det
        d[(abs(det) < 1e-10) | (d < .04) | (u < 0) | (u > 1) | (d > self.ray_max)] = np.inf
        j = np.argmin(d, axis=1)
        return pos, rays, d[np.arange(len(j)), j], [self.tipos[k] for k in j]

    def camara_en(self, pose):
        x, y, yaw = pose
        r = Rotation.from_euler("z", yaw)
        position = np.r_[x, y, 0.] + r.apply(self.camara)
        r *= Rotation.from_euler("xyz", self.cam_rpy)
        return position, r.apply([1, 0, 0]), r.apply([0, 0, 1])

    def exportar_sensores(self, intervalo=.1):
        t = np.unique(np.r_[np.arange(0, self.total, intervalo), self.total])
        poses = np.array([self.pose(i) for i in t])
        registros = [self.lidar_en(pos)[2] for pos in poses]
        camera = np.array([self.camara_en(pos) for pos in poses])
        estado = np.array([self.estado(i)[1:] for i in t])
        np.savez_compressed(self.out / "sensores_m12.npz", tiempos_s=t, base_xy_yaw=poses,
                           angulos_rad=self.angulos, lidar_m=registros, camara_axes=camera, estado=estado)
        return t, poses, np.asarray(registros), estado
