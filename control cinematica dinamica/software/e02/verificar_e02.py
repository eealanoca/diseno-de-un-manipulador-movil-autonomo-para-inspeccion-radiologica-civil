"""Regresión de navegación, paquetes CubeMars y coherencia de resultados E02."""
from ctypes import CDLL, POINTER, c_double
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

SOFT = Path(__file__).resolve().parent
RAIZ = SOFT.parents[2]
SIM = RAIZ / "control cinematica dinamica" / "estudios" / "fase9_e02"
CAD = RAIZ / "mechanical system" / "estudios" / "fase9_e02"
ELEC = RAIZ / "electrical system" / "estudios" / "e02"
sys.path.insert(0,str(SOFT/"ros2/aether_e02"))
from aether_e02.cubemars import Escala, codificar_mit, estado_mit, trama_socketcan
from aether_e02.planificador import buscar, inflar


def leer(p):
    return json.loads(p.read_text())


def probar_software(tmp):
    binario=tmp/"libaether_nav.so"
    src=SOFT/"src"
    subprocess.run(("cc","-std=c11","-Wall","-Wextra","-Werror","-fPIC","-shared","-O2",
                    str(src/"aether_nav.c"),"-lm","-o",str(binario)),check=True)
    nucleo=CDLL(str(binario)).aether_nav
    nucleo.argtypes=[POINTER(c_double)]*3
    nucleo.restype=None
    estado=(c_double*8)(0,0,0,0,0,1,0,0)
    datos=(c_double*16)(.02,0,0,0,6,5,.075,.1,.012,.02,2,.1,1,1,1,1)
    salida=(c_double*10)()
    nucleo(estado,datos,salida)
    assert int(salida[8])==0 and salida[3]>0
    estado[:]=salida[:8]
    datos[15]=0
    for campo in (6,7,8,9):
        original=datos[campo]
        datos[campo]=.6
        nucleo(estado,datos,salida)
        assert int(salida[8])==2 and salida[3]==0
        datos[campo]=original
    datos[5]=.19
    nucleo(estado,datos,salida)
    assert int(salida[8])==3 and salida[3]==0
    cpp=SOFT/"teensy"/"verificar_host.cpp"
    supervisor=tmp/"supervisor"
    subprocess.run(("g++","-std=c++17","-Wall","-Wextra","-Werror",str(cpp),"-o",str(supervisor)),check=True)
    subprocess.run([str(supervisor)],check=True)
    m=np.zeros((60,80))
    m[8:48,38:42]=100
    m[:3,:]=-1
    perfil=inflar(m,.08)
    ruta=buscar(perfil,(10,30),(68,30))
    assert ruta and any(y>=48 or y<8 for x,y in ruta) and all(not perfil[y,x] for x,y in ruta)
    m[:,38:42]=100
    assert not buscar(inflar(m,.08),(10,30),(68,30))
    escala=Escala((-12.5,12.5),(-30,30),(0,500),(0,5),(-15,15))
    assert codificar_mit(-12.5,-30,0,0,-15,escala)==bytes(8)
    comando=codificar_mit(12.5,30,500,5,15,escala)
    assert comando==b"\xff"*8 and len(trama_socketcan(1,comando))==16
    assert estado_mit(bytes([1,0,0,0,0,0]),escala)==(1,-12.5,-30,-15)
    return dict(planificador_puntos=len(ruta),nucleo_host=True,supervisor_host=True,codec_mit=True)


def verificar_modelos():
    reg=leer(CAD/"montaje_e02.json")
    for id_,ruta in (("cad_sha256","AETHER-R07-E02.FCStd"),("urdf_sha256","urdf/aether_r07_e02.urdf")):
        with (CAD/ruta).open("rb") as f:
            assert hashlib.file_digest(f,"sha256").hexdigest()==reg[id_]
    assert not reg["solapes"]
    for r in reg["rutas"]:
        assert not r["intersecciones_guia"] and r["radio_acotado_mm"]+1e-6>=r["radio_objetivo_mm"]
    fallo=leer(ELEC/"fallos_e02.json")
    assert [r["proteccion"] for r in fallo]==["BMS","BMS","fusible","fusible",
                                            "hiccup sin apertura","hiccup sin apertura","QF3","QF3"]
    coord=leer(SIM/"verificacion_coordinado_e02.json")
    assert all(coord["cotejos"].values()) and reg["urdf_sha256"]==coord["sha256_urdf"]
    return dict(rutas_conformes=len(reg["rutas"]),fallos=len(fallo),carga_coordinada_kg=coord["masa_carga_kg"])


if __name__=="__main__":
    with tempfile.TemporaryDirectory(prefix="aether-e02-verificar-") as tmp:
        r=probar_software(Path(tmp))
    r.update(verificar_modelos())
    (SIM/"verificacion_software_e02.json").write_text(json.dumps(r,indent=2)+"\n")
    print(r)
