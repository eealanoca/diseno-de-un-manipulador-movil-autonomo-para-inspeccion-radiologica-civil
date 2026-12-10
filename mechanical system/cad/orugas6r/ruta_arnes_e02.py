"""Búsqueda de recorridos de servicio entre volúmenes CAD, en milímetros."""
from heapq import heappop, heappush
from itertools import product
from math import dist

PASO = 5
MINIMO = (-170, -130, 40)
MAXIMO = (165, 130, 202)
VECINOS = ((5,0,0),(-5,0,0),(0,5,0),(0,-5,0),(0,0,5),(0,0,-5))


def limites(box):
    return tuple(getattr(box,k) for k in ("XMin","YMin","ZMin","XMax","YMax","ZMax"))


def puertos(caja, radio):
    """Candidatos dentro del margen de servicio, a 5–10 mm de la cara."""
    centro = [(caja[i]+caja[i+3])/2 for i in range(3)]
    para = []
    for i in range(3):
        ejes=[j for j in range(3) if j!=i]
        for signo in (0,1):
            for f,g in product((-.36,-.18,0,.18,.36),repeat=2):
                v=centro[:]
                v[i] = caja[i+3*signo] + (2*signo-1)*(radio+5)
                for j,frac in zip(ejes,(f,g)):
                    v[j]+=frac*(caja[j+3]-caja[j])
                para.append(tuple(PASO*round(a/PASO) for a in v))
    return list(dict.fromkeys(para))


def rutas_libres(a,b,obstaculos,radio):
    # Precomputación de celdas ocupadas por cajas expandidas. Las comprobaciones
    # exactas por sólidos se efectúan después en FreeCAD.
    bloqueados=set()
    for c in obstaculos:
        mins=[max(MINIMO[i],PASO*int((c[i]-radio)//PASO)) for i in range(3)]
        maxs=[min(MAXIMO[i],PASO*int((c[i+3]+radio)//PASO+1)) for i in range(3)]
        if any(h<l for l,h in zip(mins,maxs)):
            continue
        rangos=[range(lo,hi+1,PASO) for lo,hi in zip(mins,maxs)]
        for q in product(*rangos):
            if all(c[i]-radio < q[i] < c[i+3]+radio for i in range(3)):
                bloqueados.add(q)

    def valido(q):
        return q not in bloqueados and all(lo<=x<=hi for x,lo,hi in zip(q,MINIMO,MAXIMO))
    # Intenta un tronco recto o de dos codos con separaciones suficientes.
    # Los extremos de servicio se acercan más a las esquinas del equipo.
    def segmento(v,w):
        i=next((k for k in range(3) if v[k]!=w[k]),None)
        if i is None:
            return True
        if any(v[j]!=w[j] for j in range(3) if j!=i):
            return False
        for x in range(min(v[i],w[i]),max(v[i],w[i])+PASO,PASO):
            q=tuple(x if j==i else v[j] for j in range(3))
            if not valido(q):
                return False
        return True

    def directa(inicios,finales,minimo):
        mejor_directa=None
        coste=float("inf")
        for ini in inicios:
            for fin in finales:
                if ini==fin:
                    continue
                ejes=[i for i in range(3) if ini[i]!=fin[i]]
                cota=sum(abs(ini[i]-fin[i]) for i in ejes)
                if cota>=coste:
                    continue
                if len(ejes)==1:
                    opciones=[(ini,fin)]
                elif all(abs(ini[i]-fin[i])>=minimo for i in ejes):
                    from itertools import permutations
                    opciones=[]
                    for orden in permutations(ejes):
                        q=list(ini); r=[ini]
                        for i in orden:
                            q[i]=fin[i]; r.append(tuple(q))
                        opciones.append(r)
                else:
                    continue
                for r in opciones:
                    if all(segmento(x,y) for x,y in zip(r,r[1:])):
                        coste=cota; mejor_directa=r; break
        return mejor_directa

    fin={v for v in puertos(b,radio) if valido(v)}
    ini=[v for v in puertos(a,radio) if valido(v)]
    if not fin or not ini:
        return None
    simple=directa(ini,fin,2.1*(radio-.7)*8)
    if simple is not None:
        return simple
    mejor={}; previo={}; cola=[]
    for v in ini:
        s=(v,-1); mejor[s]=0; previo[s]=None
        heappush(cola,(min(dist(v,p) for p in fin),0,s))
    while cola:
        _,g,s=heappop(cola)
        if mejor.get(s)!=g:
            continue
        v,direccion=s
        if v in fin:
            p=[v]
            while previo[s] is not None:
                s=previo[s]; p.append(s[0])
            p=p[::-1]
            if len(p)<3:
                return p
            reducida=[p[0]]
            for x,y,z in zip(p,p[1:],p[2:]):
                if tuple(j-i for i,j in zip(x,y))!=tuple(j-i for i,j in zip(y,z)):
                    reducida.append(y)
            return reducida+[p[-1]]
        for d,delta in enumerate(VECINOS):
            w=tuple(x+y for x,y in zip(v,delta))
            if not valido(w):
                continue
            nd=g+PASO+(0 if direccion in (-1,d) else 14)
            k=(w,d)
            if nd<mejor.get(k,1e9):
                mejor[k]=nd; previo[k]=s
                heappush(cola,(nd+min(dist(w,p) for p in fin),nd,k))
    return None


def filetes(puntos, radio):
    """Arcos en esquinas ortogonales y radio limitado por los tramos vecinos."""
    resultado=[]
    radios=[]
    for a,b,c in zip(puntos,puntos[1:],puntos[2:]):
        l1=(b-a).Length; l2=(c-b).Length
        r=min(l1*.48,l2*.48,radio)
        u=(a-b)/l1; v=(c-b)/l2
        resultado.append((b+u*r,b+(u+v)*r*(1-2**-.5),b+v*r))
        radios.append(r)
    return resultado,radios
