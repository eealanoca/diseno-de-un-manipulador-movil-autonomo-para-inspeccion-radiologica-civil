"""Marco espacial elástico de AETHER R07, barrido de poses e impacto en J6."""

import argparse
import csv
from dataclasses import dataclass
from hashlib import file_digest
import json
import os
from pathlib import Path
import sys

import numpy as np
from scipy.linalg import block_diag, cho_factor, cho_solve, eigh

RAIZ = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(RAIZ))

E = 69e9
NU = .33
G = E/(2*(1+NU))
RHO = 2700.
GRAV = np.array([0., 0., -9.80665])
FLUENCIA = 240.
PERFILES = ("CH11", "SU03", "AR10", "AR16")
CUERPO_PERFIL = {"CH11": "Base", "SU03": "Base", "AR10": "Hombro", "AR16": "Codo"}
R_SENSOR_J6 = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])


def leer(ruta):
    return json.loads(ruta.read_text(encoding="utf-8"))


def cruz(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def rigido(desplazamiento):
    resultado = np.eye(6)
    resultado[:3, 3:] = -cruz(desplazamiento)
    return resultado


@dataclass(frozen=True)
class Perfil:
    inicio: np.ndarray
    final: np.ndarray
    marco: np.ndarray
    pared: float
    b: float
    h: float

    @property
    def seccion(self):
        return self.b*self.h - (self.b-2*self.pared)*(self.h-2*self.pared)

    def constantes(self):
        t, b, h = self.pared, self.b, self.h
        iy = (b*h**3-(b-2*t)*(h-2*t)**3)/12
        iz = (h*b**3-(h-2*t)*(b-2*t)**3)/12
        am = (b-t)*(h-t)
        jt = 2*t*am**2/(b+h-2*t)
        return iy, iz, jt, am

    def inercia(self):
        largo = np.linalg.norm(self.final-self.inicio)
        b, h, t = self.b, self.h, self.pared
        exterior = np.array([largo,b,h])
        interior = exterior - np.array([0.,2*t,2*t])
        volumen_e = np.prod(exterior)
        volumen_i = np.prod(interior)
        j = RHO*(volumen_e*(np.sum(exterior**2)-exterior**2)
                 - volumen_i*(np.sum(interior**2)-interior**2))/12
        return RHO*(volumen_e-volumen_i), self.marco @ np.diag(j) @ self.marco.T


def secciones(d):
    salida = {}
    for codigo, eje in zip(PERFILES, (1,2,0,0)):
        cotas = d[codigo]
        a, b = np.asarray([cotas["min_mm"], cotas["max_mm"]])*1e-3
        dimensiones = b-a
        inicio, final = (a+b)/2, (a+b)/2
        inicio[eje], final[eje] = a[eje], b[eje]
        orden = np.roll(np.arange(3), -eje)
        p = Perfil(inicio, final, np.eye(3)[:, orden], cotas["pared_mm"]*1e-3,
                   dimensiones[orden[1]], dimensiones[orden[2]])
        assert np.isclose(p.seccion * dimensiones[eje], cotas["volumen_mm3"]*1e-9)
        salida[codigo] = p
    return salida


def inercia_trasladada(masa, centro):
    return masa*(np.dot(centro, centro)*np.eye(3) - np.outer(centro,centro))


def cuerpos_residuales(datos, perfiles):
    """Resta el volumen flexible al tensor agrupado, con origen y unidades comunes."""
    salida = {}
    for nombre, d in datos["cuerpos"].items():
        masa = d["masa"]
        c = np.asarray(d["com"])
        primer_momento = masa*c
        I = np.asarray(d["inercia"]) + inercia_trasladada(masa, c)
        for codigo, p in perfiles.items():
            if CUERPO_PERFIL[codigo] == nombre:
                m, Ip = p.inercia()
                cp = (p.inicio+p.final)/2
                masa -= m
                primer_momento -= m*cp
                I -= Ip + inercia_trasladada(m, cp)
        c = primer_momento/masa
        I -= inercia_trasladada(masa, c)
        assert masa > 0 and np.min(np.linalg.eigvalsh(I)) > 0, nombre
        salida[nombre] = (masa, c, I)
    return salida


def rigidez_viga(L, p):
    k = np.zeros((12,12))
    iy, iz, jt, _ = p.constantes()
    diferencia = np.array([[1., -1.], [-1.,1.]])
    k[np.ix_([0,6],[0,6])] = E*p.seccion/L*diferencia
    k[np.ix_([3,9],[3,9])] = G*jt/L*diferencia
    for desplazamiento, giro, I, canto, signo in ((1,5,iz,p.b,1),(2,4,iy,p.h,-1)):
        ashear = 2*p.pared*canto
        phi = 12*E*I/(G*ashear*L**2)
        l2 = L*L
        base = np.array([[12.,6*L,-12.,6*L],
                         [6*L,(4+phi)*l2,-6*L,(2-phi)*l2],
                         [-12.,-6*L,12.,-6*L],
                         [6*L,(2-phi)*l2,-6*L,(4+phi)*l2]])
        ss = np.array([1,signo,1,signo])
        idx = np.array([desplazamiento,giro,desplazamiento+6,giro+6])
        k[np.ix_(idx,idx)] = E*I/(L**3*(1+phi)) * base*np.outer(ss,ss)
    return k


def bloques(nodo):
    return np.arange(6*nodo,6*nodo+6)


class Ensamblaje:
    def __init__(self, datos, perfiles, residuos, q, divisiones, impacto=False, factor_carga=1.):
        from cad.orugas6r.simulacion import cadena

        self.perfiles = perfiles
        self.origenes, self.rotaciones, self.ejes = cadena(q,datos)
        self.nodos = []
        self.tramos = []
        self.masas = []
        self.codigos = []
        malla = {}
        m = divisiones
        # CH11 se parte a ambos lados de la conexión rígida con SU03.
        for codigo in PERFILES:
            p = perfiles[codigo]
            i = {"AR10": 1, "AR16": 2}.get(codigo)
            R = np.eye(3) if i is None else self.rotaciones[i]
            O = np.zeros(3) if i is None else self.origenes[i]
            puntos = (np.linspace(p.inicio,p.final,(2*m if codigo == "CH11" else m)+1) @ R.T)+O
            anterior = {"SU03": ("CH11",m), "AR10": ("SU03",m), "AR16": ("AR10",m)}.get(codigo)
            ids = []
            for j, punto in enumerate(puntos):
                if j == 0 and anterior is not None:
                    ids.append(malla[anterior[0]][anterior[1]])
                else:
                    ids.append(len(self.nodos))
                    self.nodos.append(punto)
            malla[codigo] = ids
            masa_total, _ = p.inercia()
            n = len(ids)-1
            masa = masa_total/n
            Rot = R@p.marco
            L = np.linalg.norm(puntos[1]-puntos[0])
            k = rigidez_viga(L,p)
            giro = block_diag(Rot.T,Rot.T)
            iy, iz, _, _ = p.constantes()
            I_m = Rot @ np.diag([iy+iz,iy,iz]) @ Rot.T * masa/(2*p.seccion)
            for j, (u, v) in enumerate(zip(ids,ids[1:])):
                Bu = giro @ rigido(puntos[j]-self.nodos[u])
                Bv = giro @ rigido(puntos[j+1]-self.nodos[v])
                T = block_diag(Bu,Bv)
                ind = np.r_[bloques(u),bloques(v)]
                self.tramos.append((ind,k,T))
                self.codigos.append(codigo)
                for node, pt in ((u,puntos[j]),(v,puntos[j+1])):
                    self.masas.append((i,node,pt,masa/2,I_m))
        raiz_ch = malla["CH11"]
        self.apoyos = (raiz_ch[0], raiz_ch[-1])
        self.terminal = malla["AR16"][-1]
        self.punto_j6 = self.origenes[-1]
        self.punto_tcp = self.punto_j6+self.rotaciones[-1][:,0]*datos["tcp_m"]
        self.traslado_tcp = rigido(self.punto_tcp-self.nodos[self.terminal])
        self.traslado_j6 = rigido(self.punto_j6-self.nodos[self.terminal])
        nombres = [j["nombre"] for j in datos["juntas"]]+["Carga"]
        for k, nombre in enumerate(nombres):
            if impacto and nombre in {"Brida","Carga"}:
                continue
            i = min(k,5)
            masa, centro, I = residuos[nombre]
            R = self.rotaciones[i]
            if nombre == "Carga":
                centro = centro + np.array([datos["tcp_m"],0.,0.])
                masa *= factor_carga
                I = I*factor_carga
            pt = self.origenes[i]+R@centro
            vinculo = {0: malla["SU03"][-1], 1: malla["AR10"], 2: malla["AR16"]}.get(i,self.terminal)
            if isinstance(vinculo,list):
                vinculo = min(vinculo,key=lambda n:np.linalg.norm(self.nodos[n]-pt))
            self.masas.append((i,vinculo,pt,masa,R@I@R.T))
        # El resto de Base descarga al suelo sin atravesar este travesaño.
        self.masa_base_fija = residuos["Base"][0]
        self.grados = len(self.nodos)*6
        self.K = np.zeros((self.grados,self.grados))
        self.M = np.zeros_like(self.K)
        for indices, Klocal, T in self.tramos:
            self.K[np.ix_(indices,indices)] += T.T@Klocal@T
        for _, n, pt, masa, I in self.masas:
            H = rigido(pt-self.nodos[n])
            idx = bloques(n)
            self.M[np.ix_(idx,idx)] += H.T@block_diag(np.eye(3)*masa,I)@H
        # y<0 retiene traslaciones y torsión. y>0 desliza a lo largo del travesaño.
        a, b = self.apoyos
        fijo = np.r_[bloques(a)[[0,1,2,4]], bloques(b)[[0,2]]]
        self.libre = np.setdiff1d(np.arange(self.grados),fijo)
        i = np.ix_(self.libre,self.libre)
        self.Kl, self.Ml = self.K[i], self.M[i]
        self.factor = cho_factor(self.Kl)
        self.masa_elastica = sum(elemento[3] for elemento in self.masas)
        self.recuperacion = np.zeros((len(self.tramos),12,self.grados))
        for i, (idx,Klocal,T) in enumerate(self.tramos):
            self.recuperacion[i][:,idx] = Klocal@T

    def intensidad(self, velocidad, aceleracion, gravedad):
        casos = np.ndim(velocidad) == 2
        velocidad, aceleracion = np.atleast_2d(velocidad,aceleracion)
        o = self.origenes
        forma = (len(velocidad),6,3)
        w, a, alpha = (np.zeros(forma) for _ in range(3))
        for i, (qd,qdd) in enumerate(zip(velocidad.T,aceleracion.T)):
            zi = self.ejes[i]
            giro = qd[:,None]*zi
            if i:
                d = o[i]-o[i-1]
                a[:,i] = a[:,i-1]+np.cross(alpha[:,i-1],d)+np.cross(w[:,i-1],np.cross(w[:,i-1],d))
                alpha[:,i] = alpha[:,i-1]+np.cross(w[:,i-1],giro)
                w[:,i] = w[:,i-1]
            w[:,i] += giro
            alpha[:,i] += qdd[:,None]*zi
        f = np.zeros((len(velocidad),self.grados))
        for i,n,pt,masa,I in self.masas:
            A, Nm = np.broadcast_to(gravedad,(len(f),3)), np.zeros((len(f),3))
            if i is not None:
                r = pt-o[i]
                A = A-a[:,i]-np.cross(alpha[:,i],r)-np.cross(w[:,i],np.cross(w[:,i],r))
                Nm = -alpha[:,i]@I.T-np.cross(w[:,i],w[:,i]@I.T)
            F = masa*A
            idx = bloques(n)
            f[:,idx] += np.c_[F,Nm+np.cross(pt-self.nodos[n],F)]
        return f if casos else f[0]

    def equilibrio(self, f):
        salida = np.zeros(self.grados)
        salida[self.libre] = cho_solve(self.factor,f[self.libre])
        return salida

    def magnitudes(self, u):
        u = np.atleast_2d(u)
        desplazamiento = u[:,bloques(self.terminal)]@self.traslado_tcp.T
        esfuerzos = np.einsum("ted,sd->ste",self.recuperacion,u,optimize=True)
        salida = dict(TCP_mm=1e3*np.linalg.norm(desplazamiento[:,:3],axis=1),
                      TCP_x_mm=1e3*desplazamiento[:,0],TCP_y_mm=1e3*desplazamiento[:,1],
                      TCP_z_mm=1e3*desplazamiento[:,2])
        for codigo,p in self.perfiles.items():
            muestras = esfuerzos[:,np.asarray(self.codigos)==codigo,:].reshape(len(u),-1,6)
            N,Vy,Vz,T,My,Mz = np.moveaxis(np.abs(muestras),-1,0)
            iy,iz,_,am = p.constantes()
            normal = N/p.seccion+My*p.h/(2*iy)+Mz*p.b/(2*iz)
            cortante = T/(2*am*p.pared)+Vy/(2*p.b*p.pared)+Vz/(2*p.h*p.pared)
            vm = np.sqrt(normal**2+3*cortante**2)
            salida[codigo+"_MPa"] = np.max(vm,axis=1)*1e-6
        return salida

    def transitorio(self, t, fuerza, zeta):
        """Newmark de aceleración media en coordenadas modales completas."""
        valores, modos = eigh(self.Kl,self.Ml)
        assert valores[0]>0
        w = np.sqrt(valores)
        wm, wn = w[0],w[3]
        beta_r = 2*zeta/(wm+wn)
        alpha_r = beta_r*wm*wn
        c = alpha_r+beta_r*valores
        fr = fuerza[:,self.libre]@modos
        h = t[1]-t[0]
        denominador = 1.+c*h/2+valores*h*h/4
        uu = np.empty_like(fr)
        vv = np.empty_like(fr)
        aa = np.empty_like(fr)
        uu[0] = fr[0]/valores
        vv[0] = aa[0] = 0.
        for i in range(1,len(t)):
            p = uu[i-1]+h*vv[i-1]+h*h*aa[i-1]/4
            v = vv[i-1]+h*aa[i-1]/2
            aa[i] = (fr[i]-c*v-valores*p)/denominador
            uu[i] = p+h*h*aa[i]/4
            vv[i] = v+h*aa[i]/2
        d = np.zeros((len(t),self.grados))
        d[:,self.libre] = uu@modos.T
        residuo = (np.max(np.abs(aa+vv*c+uu*valores-fr)) / np.max(np.abs(fr)))
        energia = .5*np.sum(vv**2 + uu**2*valores,axis=1)
        v_media = .5*(vv[1:]+vv[:-1])
        du = np.diff(uu,axis=0)
        trabajo = np.cumsum(np.sum(.5*(fr[1:]+fr[:-1])*du,axis=1))
        perdida = h*np.cumsum(np.sum(v_media**2*c,axis=1))
        error_energia = energia[1:]-energia[0]+perdida-trabajo
        error_rel = np.max(np.abs(error_energia))/max(np.max(energia),np.max(np.abs(trabajo)))
        # Reacciones en las coordenadas cinemáticamente retenidas del travesaño.
        apoyos_z = np.array([bloques(n)[2] for n in self.apoyos])
        ia = np.ix_(apoyos_z,self.libre)
        ca = alpha_r*self.M[ia]+beta_r*self.K[ia]
        Rz = (uu@modos.T@self.K[ia].T + vv@modos.T@ca.T + aa@modos.T@self.M[ia].T
              - fuerza[:,apoyos_z])
        return d,w[:6]/(2*np.pi),residuo,error_rel,Rz


def serie(ruta):
    return np.genfromtxt(ruta,delimiter=",",names=True,encoding="utf-8")


def campos(t, nombre):
    return np.column_stack([t[nombre.format(i)] for i in range(1,7)])


def grabar_csv(ruta, columnas):
    with ruta.open("w",newline="",encoding="utf-8") as archivo:
        escritor = csv.writer(archivo)
        escritor.writerow(columnas)
        escritor.writerows(zip(*columnas.values()))


def envolvente(columnas, caso, q_critica, factor):
    resultados = {}
    for campo in ("TCP_mm",*(f"{code}_MPa" for code in PERFILES)):
        valores = columnas[campo]
        i = int(np.argmax(valores))
        lectura = dict(valor=float(valores[i]), caso=str(caso[i]), t_s=float(columnas["t_s"][i]),
                       q_deg=np.degrees(q_critica[i]).tolist(), indice=i)
        if campo.endswith("_MPa"):
            lectura["U"] = lectura["valor"]*factor/FLUENCIA
        resultados[campo] = lectura
    return resultados


def barrer(salida, destino, datos, perfiles, residuos, divisiones, factor):
    distintos = {}
    cero = np.zeros(6)
    apoyo = leer(salida/"entradas_corte_r07.json")["configuracion"]
    base = dict(t_s=[], caso=[], TCP_mm=[], TCP_x_mm=[], TCP_y_mm=[], TCP_z_mm=[],
                **{codigo+"_MPa":[] for codigo in PERFILES}, R_yneg_N=[],R_ypos_N=[])
    for nombre, estatico in (("estatica",True),("inercial",False)):
        columnas = {clave:[] for clave in base}
        qs = []
        condiciones = []
        residuo_max = 0.
        if estatico:
            archivos = [("mesa_2kg","trayectoria_r07.csv",1.),
                        ("mesa_2_5kg","trayectoria_r07.csv",1.25),
                        ("orientacion_2kg","orientacion_r07.csv",1.)]
        else:
            archivos = [("mesa_nominal","control_nominal_r07.csv",1.),
                        ("mesa_con_perturbacion","control_par_externo_j2_r07.csv",1.),
                        ("orientacion","control_orientacion_r07.csv",1.),
                        ("mesa_2_2kg","trayectoria_prueba_r07.csv",1.1)]
        escenarios = []
        for caso, nombre_csv, masa_carga in archivos:
            bruto = serie(salida/nombre_csv)
            Q = campos(bruto,"q{}_rad")
            V = np.zeros_like(Q) if estatico else campos(bruto,"qd{}_rad_s")
            A = np.zeros_like(Q) if estatico else campos(bruto,"qdd{}_rad_s2")
            escenarios.append((caso,masa_carga,GRAV,zip(bruto["t_s"],Q,V,A)))
        if estatico:
            estiba = next(p for p in apoyo if p["id"]=="estiba_en_pendiente_freno_preaplicado")
            escenarios.append(("estiba_pendiente",1., -np.array(estiba["gravedad_equivalente_m_s2"]),
                               [(0.,estiba["q_rad"],cero,cero)]))
        for caso,masa_carga,g,estados in escenarios:
            for t,q,v,a in estados:
                modelo = Ensamblaje(datos,perfiles,residuos,q,divisiones,factor_carga=masa_carga)
                f = modelo.intensidad(v,a,g)
                u = modelo.equilibrio(f)
                reacs = modelo.K@u-f
                residuo_max = max(residuo_max,np.max(np.abs(reacs[modelo.libre])))
                columnas["t_s"].append(t)
                columnas["caso"].append(caso)
                for etiqueta,valores in modelo.magnitudes(u).items():
                    columnas[etiqueta].append(float(valores[0]))
                for i,lado in zip(modelo.apoyos,("yneg","ypos")):
                    columnas[f"R_{lado}_N"].append(float(reacs[bloques(i)][2]))
                qs.append(q)
                condiciones.append((v,a,g,masa_carga))
        for i in range(6):
            columnas[f"q{i+1}_deg"] = np.degrees(np.asarray(qs)[:,i])
        grabar_csv(destino/f"envolvente_{nombre}.csv",columnas)
        extremos = envolvente(columnas,columnas["caso"],qs,factor)
        diferencias = {}
        for etiqueta, pico in extremos.items():
            i = pico["indice"]
            v,a,g,masa = condiciones[i]
            fino = Ensamblaje(datos,perfiles,residuos,qs[i],divisiones+2,factor_carga=masa)
            f = fino.intensidad(v,a,g)
            vf = float(fino.magnitudes(fino.equilibrio(f))[etiqueta][0])
            diferencias[etiqueta] = dict(malla_refinada=vf, diferencia_rel=abs(vf/pico["valor"]-1))
        distintos[nombre] = dict(respuestas=extremos,muestras=len(qs),residuo_libre=residuo_max,
                                 cotejo_malla=diferencias)
        print(nombre,len(qs),"muestras",flush=True)
    return distintos


def impacto(salida, entrada, destino, datos, perfiles, residuos, divisiones, factor, paso):
    sobremesa = leer(salida/"resumen_simscape_impacto_r07.json")
    posturas = {r["id"]:r["q_rad"] for r in leer(salida/"entradas_corte_r07.json")["configuracion"]}
    resultados = {}
    for caso in sobremesa["casos"]:
        from cad.orugas6r.simulacion import cadena

        tag = caso["caso"]
        clave = tag+"_"+caso["escenario"]
        nombre = f"impacto_{clave}_r07.csv"
        ruta = entrada/nombre
        if not ruta.is_file():
            ruta = salida/nombre
        with ruta.open("rb") as archivo:
            hash_traza = file_digest(archivo,"sha256").hexdigest()
        bruto = serie(ruta)
        t0 = bruto["t_s"]
        carga = np.column_stack([bruto[f"J6_{letra}{e}_{unidad}"]
                                for letra,unidad in (("F","N"),("M","Nm")) for e in "xyz"])
        hay_q = all(f"q{i}_rad" in bruto.dtype.names for i in range(1,7))
        q = campos(bruto,"q{}_rad") if hay_q else np.tile(posturas[tag],(len(bruto),1))
        idx = int(np.argmax(np.linalg.norm(carga[:,:3],axis=1)))
        q_ref = q[idx]
        t = np.linspace(t0[0],t0[-1],round((t0[-1]-t0[0])/paso)+1)
        amplitud = np.column_stack([np.interp(t,t0,carga[:,i]) for i in range(6)])
        qs = np.column_stack([np.interp(t,t0,q[:,i]) for i in range(6)])
        hay_inercia = all(f"qdd{i}_rad_s2" in bruto.dtype.names and f"qd{i}_rad_s" in bruto.dtype.names
                          for i in range(1,7))
        if hay_inercia:
            v = np.column_stack([np.interp(t,t0,bruto[f"qd{i}_rad_s"]) for i in range(1,7)])
            a = np.column_stack([np.interp(t,t0,bruto[f"qdd{i}_rad_s2"]) for i in range(1,7)])
        else:
            v = a = np.zeros((len(t),6))
        rotacion = (np.array([cadena(qq,datos)[1][-1]@R_SENSOR_J6 for qq in qs])
                    if hay_q else cadena(q_ref,datos)[1][-1]@R_SENSOR_J6)
        fuer = np.einsum("...ij,...j->...i",rotacion,amplitud[:,:3])
        mom = np.einsum("...ij,...j->...i",rotacion,amplitud[:,3:])

        def resolver(n,hist_t,fs,ms,vs,ac,zeta=.02):
            mod = Ensamblaje(datos,perfiles,residuos,q_ref,n,impacto=True)
            f = mod.intensidad(vs,ac,GRAV)
            f[:,bloques(mod.terminal)] += np.c_[fs,ms]@mod.traslado_j6
            u, frecuencias, residuo, energia, Rz = mod.transitorio(hist_t,f,zeta)
            respuestas = mod.magnitudes(u)
            return respuestas, frecuencias, residuo, energia, Rz

        resp, frecuencias, residuo, energia, Rz = resolver(divisiones,t,fuer,mom,v,a)
        columnas = dict(t_s=t, **resp,
                        **{f"Fj6_{e}_N":fuer[:,i] for i,e in enumerate("xyz")},
                        **{f"Mj6_{e}_Nm":mom[:,i] for i,e in enumerate("xyz")},
                        R_yneg_N=Rz[:,0],R_ypos_N=Rz[:,1])
        for i in range(6):
            columnas[f"q{i+1}_deg"] = np.degrees(qs[:,i])
        grabar_csv(destino/f"impacto_{clave}.csv",columnas)
        est = envolvente(columnas,np.full(len(t),clave),qs,factor)
        resumen = dict(respuestas=est, frecuencias_Hz=frecuencias.tolist(), residuo_modal_rel=residuo,
                       q_ref_deg=np.degrees(q_ref).tolist(), t_ref_s=float(t0[idx]),
                       muestras=len(t), q_medida=hay_q, fuerza_pico_J6_N=float(np.linalg.norm(carga[idx,:3])),
                       error_trabajo_rel=energia,inercia_prescrita_urdf=hay_inercia,sha256_traza=hash_traza)
        if caso["escenario"] in {"mesa_rigida","mesa_nominal","mesa_complaciente"} and tag == "sensibilidad_cierre_lento":
            resultados_sensibilidad = {}
            for id_, n, muestras, vs, ac, zeta in (
                ("malla_2",2,slice(None),v,a,.02),
                ("malla_6",6,slice(None),v,a,.02),
                ("paso_doble",divisiones,slice(None,None,2),v,a,.02),
                ("zeta_1pct",divisiones,slice(None),v,a,.01),
                ("zeta_4pct",divisiones,slice(None),v,a,.04),
                ("torsor_y_peso",divisiones,slice(None),np.zeros_like(v),np.zeros_like(a),.02),
            ):
                extra, fm, *_ = resolver(n,t[muestras],fuer[muestras],mom[muestras],vs[muestras],ac[muestras],zeta)
                resultados_sensibilidad[id_] = {
                    "picos": {etiqueta:float(np.max(extra[etiqueta])) for etiqueta in est},
                    "f1_Hz":float(fm[0]),
                }
            resumen["sensibilidad"] = resultados_sensibilidad
        resultados[clave] = resumen
        print(clave,"q medida" if hay_q else "q inicial",round(est["TCP_mm"]["valor"],3),"mm",flush=True)
    return resultados


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("salida",type=Path)
    parser.add_argument("destino",type=Path)
    parser.add_argument("--impacto",type=Path)
    parser.add_argument("--divisiones",type=int,default=4)
    parser.add_argument("--paso",type=float,default=0.0001)
    parser.add_argument("--solo-impacto",action="store_true")
    args = parser.parse_args()
    if args.divisiones<2 or args.paso<=0:
        parser.error("Se requieren al menos dos divisiones y un paso positivo.")
    s, d = args.salida.resolve(), args.destino
    os.environ["AETHER_CONFIG_CAD"] = str(s/"configuracion_cad.json")
    d.mkdir(parents=True,exist_ok=True)
    datos = leer(s/"propiedades_r07.json")
    conf = leer(s/"configuracion_cad.json")
    archivo = leer(s/"perfiles_r07.json")
    with (s/"AETHER-R07.FCStd").open("rb") as modelo:
        huella = file_digest(modelo,"sha256").hexdigest()
    assert huella == archivo["sha256_cad"] == leer(s/"resumen_simscape_impacto_r07.json")["sha256_CAD"]
    p = secciones(archivo["secciones"])
    r = cuerpos_residuales(datos,p)
    factor=conf["carga_r04"]["factor_fluencia"]
    ruta = d/"resumen.json"
    caso_normal = Ensamblaje(datos,p,r,np.radians(conf["estiba_deg"]),args.divisiones)
    np.testing.assert_allclose(caso_normal.masa_elastica+r["Base"][0], sum(c["masa"] for c in datos["cuerpos"].values()))
    previo = leer(ruta)["barridos"] if args.solo_impacto else barrer(s,d,datos,p,r,args.divisiones,factor)
    imp = impacto(s,args.impacto or s,d,datos,p,r,args.divisiones,factor,args.paso)
    maximo = {magnitud:max((c["respuestas"][magnitud] for c in imp.values()),key=lambda col:col["valor"])
              for magnitud in next(iter(imp.values()))["respuestas"]}
    resumen = dict(revision=datos["revision"], sha256_cad=huella,
                   parametros=dict(E_MPa=E/1e6,G_MPa=G/1e6,nu=NU,rho_kg_m3=RHO, fluencia_MPa=FLUENCIA,
                                   factor_fluencia=factor,paso_s=args.paso,zeta=.02,
                                   divisiones=args.divisiones,elementos=len(caso_normal.tramos),
                                   masa_base_fija_kg=r["Base"][0],masa_flexible_kg=caso_normal.masa_elastica),
                   barridos=previo,casos_impacto=imp,envolvente_impacto=maximo)
    ruta.write_text(json.dumps(resumen,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")


if __name__ == "__main__":
    main()
