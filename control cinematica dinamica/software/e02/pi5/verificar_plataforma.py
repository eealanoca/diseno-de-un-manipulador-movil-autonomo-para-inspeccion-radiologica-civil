#!/usr/bin/env python3
"""Comprueba el paquete de banco instalado, la ABI y la ejecución en Jazzy."""

import argparse
import ctypes
import os
from pathlib import Path
import platform
import re
import runpy
import subprocess
import sys


ABI = {"arm64": ("aarch64", 183), "amd64": ("x86_64", 62)}
ARGUMENTOS = {
    "scan", "depth", "imu", "teensy", "serial_device", "lidar", "lidar_ip",
    "can", "can_interfaz", "can_configuracion", "mirion", "mirion_host",
    "mirion_puerto", "mirion_origen", "mirion_estado", "mirion_sonda",
}


def comando(*args):
    return subprocess.run(args, check=True, capture_output=True, text=True, timeout=20).stdout


def comprobar_elf(ruta, maquina_esperada):
    with Path(ruta).open("rb") as archivo:
        encabezado = archivo.read(20)
    if len(encabezado) != 20 or encabezado[:6] != b"\x7fELF\x02\x01":
        raise RuntimeError(f"Se esperaba un ELF64 little-endian en {ruta}.")
    maquina = int.from_bytes(encabezado[18:20], "little")
    if maquina != maquina_esperada:
        raise RuntimeError(f"ABI errónea en {ruta}: e_machine={maquina}.")
    print(f"ELF64 e_machine={maquina}: {ruta}", flush=True)


def comprobar_entorno(arquitectura):
    maquina, valor_elf = ABI[arquitectura]
    arquitectura_dpkg = comando("dpkg", "--print-architecture").strip()
    maquina_observada = platform.machine()
    print(f"Arquitecturas observadas: uname={maquina_observada}, dpkg={arquitectura_dpkg}.", flush=True)
    if maquina_observada != maquina or arquitectura_dpkg != arquitectura:
        raise RuntimeError(f"Se requieren dpkg={arquitectura} y uname={maquina}.")
    if os.environ.get("ROS_DISTRO") != "jazzy":
        raise RuntimeError("Cargue el entorno Jazzy y el overlay instalado.")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ.setdefault("ROS_DOMAIN_ID", "92")
    return valor_elf


def verificar(ws, arquitectura):
    if sys.flags.optimize:
        raise RuntimeError("Ejecute la prueba sin -O ni PYTHONOPTIMIZE.")
    valor_elf = comprobar_entorno(arquitectura)
    comprobar_elf(sys.executable, valor_elf)
    import aether_e02
    from rclpy.impl.implementation_singleton import rclpy_implementation

    prefijo = Path(comando("ros2", "pkg", "prefix", "aether_e02").strip()).resolve()
    paquete = Path(aether_e02.__file__).resolve()
    if not prefijo.is_relative_to(ws / "install") or not paquete.is_relative_to(prefijo):
        raise RuntimeError(f"aether_e02 debe importarse desde la instalación de {ws}.")
    comprobar_elf(rclpy_implementation.__file__, valor_elf)
    biblioteca = ws / "bin" / "libaether_nav.so"
    comprobar_elf(biblioteca, valor_elf)
    ctypes.CDLL(str(biblioteca))
    declarados = comando("ros2", "launch", "aether_e02", "banco_pi.launch.py", "--show-args")
    if not ARGUMENTOS <= set(re.findall(r"^[ \t]*'([a-z_]+)':", declarados, re.MULTILINE)):
        raise RuntimeError("Faltan argumentos del arranque de banco instalado.")
    print(f"Arranque de banco instalado: {len(ARGUMENTOS)} argumentos comprobados.", flush=True)

    # Conservar el paquete instalado en sys.modules antes de la prueba de banco.
    # La prueba usa una seudoterminal y no conecta dispositivos del robot.
    runpy.run_path(str(Path(__file__).with_name("verificar_banco.py")), run_name="__main__")
    print(f"Banco ROS 2 Jazzy y seudoterminal completados en {arquitectura}.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arquitectura", choices=ABI, default="arm64")
    parser.add_argument("--workspace", type=Path, required=True)
    args = parser.parse_args()
    try:
        verificar(args.workspace.resolve(), args.arquitectura)
    except (OSError, RuntimeError, ImportError, subprocess.SubprocessError) as exc:
        print(f"Verificación incompleta: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
