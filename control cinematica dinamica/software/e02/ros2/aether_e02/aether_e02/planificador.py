"""Planificación cuadriculada, con inflación circular y espacios desconocidos bloqueados."""
from heapq import heappop, heappush
import math
import numpy as np


def inflar(mapa, resolucion, radio=.31):
    if mapa.ndim!=2 or not math.isfinite(resolucion) or resolucion<=0:
        raise ValueError("El mapa requiere dos dimensiones y resolución positiva.")
    ocupado=(mapa<0)|(mapa>=50)
    c=math.ceil(radio/resolucion)
    extendido=np.pad(ocupado,c,constant_values=True)
    salida=ocupado.copy()
    h,w=mapa.shape
    for dy in range(-c,c+1):
        for dx in range(-c,c+1):
            if math.hypot(dx,dy)*resolucion<=radio:
                salida |= extendido[c+dy:c+dy+h,c+dx:c+dx+w]
    return salida


def buscar(ocupado, origen, destino):
    h,w=ocupado.shape
    dentro=lambda a: 0<=a[0]<w and 0<=a[1]<h and not ocupado[a[1],a[0]]
    if not dentro(origen) or not dentro(destino):
        return []
    heap=[(math.dist(origen,destino),0.0,origen)]
    dist={origen:0.0}
    antes={}
    while heap:
        _,g,p=heappop(heap)
        if g!=dist[p]:
            continue
        if p==destino:
            ruta=[p]
            while ruta[-1] in antes:
                ruta.append(antes[ruta[-1]])
            return list(reversed(ruta))
        x,y=p
        for dx,dy in ((1,0),(0,1),(-1,0),(0,-1),(1,1),(-1,1),(-1,-1),(1,-1)):
            q=x+dx,y+dy
            if not dentro(q) or (dx and dy and not (dentro((x+dx,y)) and dentro((x,y+dy)))):
                continue
            v=g+math.hypot(dx,dy)
            if v<dist.get(q,math.inf):
                dist[q]=v
                antes[q]=p
                heappush(heap,(v+math.dist(q,destino),v,q))
    return []
