"""Casos elásticos de perfiles de la revisión de orugas y brazo 6R."""

import argparse
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))

from cad.fase7.fem import resolver

CASOS = {
  "AR10":{"eje":0,"direccion":2,"fuerza":-52.0,"momento":7500.0,"signo_cupla":1},
  "AR16":{"eje":0,"direccion":2,"fuerza":-26.0,"momento":6500.0,"signo_cupla":1},
  "SU03":{"eje":2,"direccion":0,"fuerza":45.0,"momento":24000.0,"signo_cupla":-1},
}

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--salida",type=Path,default=ROOT/"build/redisenio")
    p.add_argument("--ccx",required=True)
    args=p.parse_args()
    salida=args.salida.resolve()
    perfiles=json.loads((salida/"perfiles_r02.json").read_text())
    resultados={}
    for codigo,caso in CASOS.items():
        niveles=[resolver(codigo,h,salida,args.ccx,caso,perfiles[codigo]) for h in (8.0,5.0,3.8)]
        delta=abs(niveles[-1]["flecha_fem_mm"]/niveles[-2]["flecha_fem_mm"]-1)
        resultados[codigo]={"carga":caso,"niveles":niveles,"variacion_relativa_final":delta}
        print(codigo,niveles[-1],delta,flush=True)
    (salida/"fem_r02.json").write_text(json.dumps(resultados,indent=2)+"\n")
