"""Acopla el calor del ducto con conducción del mamparo y aire interior confinado."""
from dataclasses import dataclass
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

from caso_foam import CONFIG, CP, DUCT, FAN, HS, RHO

PAR = CONFIG["ensayo"]


@dataclass(frozen=True)
class Condicion:
    nombre: str
    potencia_W: float
    eficiencia: float
    otros_W: float
    h_exterior: float = PAR["h_panel_exterior_W_m2K"]
    resistencia_brida: float = .19
    contacto_extra: float = .014
    multiplicador_UA: float = 1.


def termica(cond, datos, nivel=4):
    ta = PAR["temperatura_ambiente_C"]
    al = PAR["conductividad_aluminio_W_mK"]
    thick = CONFIG["mamparo_mm"]*.001
    ay, az = .268, .170
    ny,nz=round(ay/(nivel*.001)),round(az/(nivel*.001))
    hy,hz=ay/ny,az/nz
    yy,zz = np.meshgrid((np.arange(ny)+.5)*hy-ay/2,(np.arange(nz)+.5)*hz+.038)
    cy,cz = np.array(CONFIG["centro_mm"][1:])*.001
    recess=CONFIG["receso"]
    wy,wz = np.array(recess["ventana_mm"])*.001
    ry,rz = np.array([recess["ancho_mm"],recess["alto_mm"]])*.001
    window = (abs(yy-cy)<wy/2) & (abs(zz-cz)<wz/2)
    flange = ~window & (abs(yy-cy)<=ry/2) & (abs(zz-cz)<=rz/2)
    shell = ~window & ~flange
    number = np.full(window.shape, -1, dtype=int)
    number[~window] = np.arange(np.sum(~window))
    last = int(np.sum(~window))
    case, plate, sink, cavity = range(last,last+4)
    row, col, vals = [],[],[]
    power=np.zeros(last+4)
    q_loss=cond.potencia_W*(1/cond.eficiencia-1)
    power[case]=q_loss
    power[cavity]=cond.otros_W

    def append(i,j,v):
        row.append(i); col.append(j); vals.append(v)

    def link(i,j, g):
        append(i,i,g); append(j,j,g)
        append(i,j,-g); append(j,i,-g)

    def boundary(i, g, temp):
        append(i,i,g)
        power[i]+=g*temp

    for r,c in zip(*np.nonzero(~window)):
        i=number[r,c]
        if r+1<nz and number[r+1,c]>=0:
            link(i,number[r+1,c],al*thick*hy/hz)
        if c+1<ny and number[r,c+1]>=0:
            link(i,number[r,c+1],al*thick*hz/hy)
        link(i,cavity,PAR["h_panel_interior_W_m2K"]*hy*hz)
        if shell[r,c]:
            boundary(i,cond.h_exterior*hy*hz,ta)
        if flange[r,c]:
            link(plate,i,1/(flange.sum()*cond.resistencia_brida))

    q_air=datos["q_outlet_L_s"]*.001
    t_in=ta+FAN["potencia_W"]/(RHO*CP*q_air)
    ua=cond.multiplicador_UA*min(datos["UA_convectivo_W_K"],datos["UA_por_pared_W_K"])
    L=HS["longitud_mm"]*.001
    fin=(HS["altura_mm"]-HS["base_mm"])*.001
    e=HS["espesor_aleta_mm"]*.001
    nt=len(HS["centros_aleta_mm"])
    area_fin=L*((2*nt-2)*fin+nt*e)
    area_base = L*(HS["ancho_mm"]*.001-nt*e)
    h=ua/(area_fin+area_base)
    ml=np.sqrt(2*h/(al*e))*(fin+e/2)
    eta=np.tanh(ml)/ml
    ua_eff=h*(area_base+eta*area_fin)
    contact_area=.060*.0569
    rpad=CONFIG["pad_mm"]*.001/(PAR["conductividad_interfaz_W_mK"]*contact_area)
    rmetal=CONFIG["receso"]["placa_mm"]*.0005/(al*contact_area)
    r1=rpad+rmetal+cond.contacto_extra
    r2=rpad+rmetal+.009+cond.contacto_extra
    link(case,plate,1/r1)
    link(plate,sink,1/r2)
    link(case,cavity,PAR["h_panel_interior_W_m2K"]*.0086)
    boundary(sink,ua_eff,t_in)
    g_other=PAR["h_resto_gabinete_W_m2K"]*PAR["area_resto_gabinete_m2"]
    boundary(cavity,g_other,ta)
    mat=coo_matrix((vals,(row,col)),shape=(last+4,last+4)).tocsc()
    temp=spsolve(mat,power)
    map_=np.ma.masked_all(yy.shape)
    map_[~window]=temp[number[~window]]
    qb=float(np.sum((map_[shell]-ta)*cond.h_exterior*hy*hz))
    qc=float(ua_eff*(temp[sink]-t_in))
    qr=float(g_other*(temp[cavity]-ta))
    ebal=100*abs(qb+qc+qr-q_loss-cond.otros_W)/(q_loss+cond.otros_W)
    ans={"nombre":cond.nombre,"potencia_util_W":cond.potencia_W,"perdidas_U1_W":q_loss,
         "ventilador_W":FAN["potencia_W"],"otros_W":cond.otros_W,
         "carcasa_C":float(temp[case]),"cartucho_C":float(temp[plate]),"disipador_C":float(temp[sink]),
         "aire_interior_medio_C":float(temp[cavity]),"entrada_ducto_C":float(t_in),
         "salida_ducto_ponderada_C":float(t_in+qc/(RHO*CP*q_air)),
         "mamparo_max_C":float(map_.max()),"mamparo_min_C":float(map_.min()),
         "calor_ducto_W":qc,"calor_mamparo_exterior_W":qb,"calor_resto_casco_W":qr,
         "R_pad_K_W":rpad,"R1_K_W":r1,"R2_K_W":r2,"h_aire_equiv_W_m2K":h,
         "eficiencia_aleta":eta,"UA_efectivo_W_K":ua_eff,"error_balance_pct":ebal,
         "celdas_mamparo":last,"resistencia_brida_K_W":cond.resistencia_brida,
         "h_exterior_W_m2K":cond.h_exterior}
    assert ebal<1e-6
    return ans,(yy,zz,map_)
