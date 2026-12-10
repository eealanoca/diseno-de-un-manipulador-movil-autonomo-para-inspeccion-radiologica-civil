"""Cajas exteriores del recinto en coordenadas x, y, z, en metros."""


def cerramiento(recinto):
    w, h = recinto["limites_m"]
    z, e = recinto["altura_m"], recinto["envolvente_m"]
    muros = recinto.get("espesor_muros_m", {})
    x0, y0 = -muros.get("oeste", e), -muros.get("sur", e)
    x1, y1 = w + muros.get("este", e), h + muros.get("norte", e)
    techo = recinto.get("espesor_cubierta_m", e)
    frente = recinto.get("frente_lateral")
    salida = [("muro_norte", (0, h, 0), (w, y1, z)),
              ("muro_este", (w, y0, 0), (x1, y1, z))]
    if y0 < 0:
        salida.append(("muro_sur", (0, y0, 0), (w, 0, z)))
    if frente:
        a, b = frente["y_puerta_m"]
        retorno = x0 - frente["espesor_retorno_m"]
        hp = frente["altura_puerta_m"]
        xp = -frente["espesor_hoja_m"]
        salida.extend([
            ("muro_oeste", (x0, b, 0), (0, y1, z)),
            ("muro_oeste_retorno", (retorno, b, 0), (x0, frente["fin_retorno_y_m"], z)),
            ("muro_oeste_pie", (retorno, y0, 0), (0, a, z)),
            ("muro_oeste_dintel", (x0, a, hp), (0, b, z)),
            ("puerta_personal", (xp, a, 0), (0, b, hp)),
        ])
    else:
        salida.append(("muro_oeste", (x0, y0, 0), (0, y1, z)))
    frente_carga=recinto.get("plataforma_frontal")
    if frente_carga:
        a,b,c,d=frente_carga["limites_m"]
        u,v,w,_=frente_carga["canal_m"]
        piso=frente_carga["altura_m"]
        salida.extend([("plataforma_ala_oeste",(a,b,-e),(u,d,piso)),
                       ("plataforma_ala_este",(w,b,-e),(c,d,piso)),
                       ("plataforma_travesano",(u,b,-e),(w,v,piso)),
                       ("plataforma_lecho",(u,v,-e),(w,d,0))])
    escalon = recinto.get("cubierta_escalonada")
    if escalon:
        x = escalon["separacion_x_m"]
        lateral = z + escalon["espesor_lateral_m"]
        salida.extend([("cubierta", (x, y0, z), (x1, y1, z + techo)),
                       ("cubierta_lateral", (x0, y0, z), (x, y1, lateral))])
        if frente:
            salida.append(("cubierta_retorno", (retorno, y0, z),
                           (x0, frente["fin_retorno_y_m"], lateral)))
    else:
        salida.append(("cubierta", (x0, y0, z), (x1, y1, z + techo)))
    return salida


def perfil_chaflan(caja):
    x,y,X,Y=caja["xmin_ymin_xmax_ymax_m"]
    corte=caja["chaflan_noroeste_m"]
    return [(x,y),(X,y),(X,Y),(x+corte,Y),(x,Y-corte)]


def prisma(perfil,z,Z):
    n=len(perfil)
    v=[[*xy,h] for h in (z,Z) for xy in perfil]
    f=[(0,i+1,i) for i in range(1,n-1)]+[(n,n+i,n+i+1) for i in range(1,n-1)]
    for i in range(n):
        j=(i+1)%n
        f.extend(((i,j,n+j),(i,n+j,n+i)))
    return v,f
