function [accion, pares, orden_q, orden_v, orden_par, habilitaciones] = ley_coordinada_e01(qr,vr,ff,referencia,velref,aceref,fase,q,vq,estado,vel,cfg)
% Control exterior coordenado. I y D corresponden a +Y y -Y del robot.
fase=round(fase);
estado=estado(:); vel=vel(:); aceref=aceref(:);
m=cfg(1); iz=cfg(2); r=cfg(3); b=cfg(4); crod=cfg(5);
qs=cfg(6:11); gqs=cfg(12:17);
q0=cfg(18:23); gq0=cfg(24:29);
p0=cfg(30:32); pf=cfg(33:35);
estiba=max(abs(q(:)-qs(:)))<=cfg(36) && max(abs(vq))<=0.10;
quieta=norm(vel(1:2))<=cfg(37) && abs(vel(3))<=cfg(38);
en_destino=norm(estado(1:2)-pf(1:2))<=0.025 && abs(estado(3)-pf(3))<=0.035;
traccion=(fase==3) && estiba;
manipular=quieta && (fase==1 || (fase==5 && en_destino));
habilitaciones=double([traccion;manipular;estiba;quieta]);
orden_q=qr(:); orden_v=vr(:); orden_par=ff(:);
if (fase==1 || fase==5) && ~manipular
    orden_v=zeros(6,1);
    if fase==1
        orden_q=q0; orden_par=gq0;
    else
        orden_q=qs; orden_par=gqs;
    end
end
p=estado(:); v=vel(:);
cab=[cos(p(3));sin(p(3))];
lat=[-cab(2);cab(1)];
pares=zeros(2,1);
if traccion
    e=referencia(:)-p;
    dv=velref(:)-v;
    f=m*(cab.'*aceref(1:2))+180*(cab.'*e(1:2))+85*(cab.'*dv(1:2));
    f=f+crod*m*9.80665*tanh((cab.'*velref(1:2))/0.04);
    % Momento resistente por giro sobre huella rectangular uniforme.
    mr=cfg(39)*m*9.80665*cfg(40)/4;
    mz=iz*aceref(3)+48*e(3)+15*dv(3)+mr*tanh(velref(3)/0.04);
    pares=min(max(r*[0.5*f-mz/b;0.5*f+mz/b],-8.3),8.3);
    rod=crod*m*9.80665*tanh((cab.'*v(1:2))/0.04);
    fuerza=cab*(sum(pares)/r-rod)+lat*(-380*(lat.'*v(1:2)));
    giro=b*(pares(2)-pares(1))/(2*r)-mr*tanh(v(3)/0.04);
else
    ancla=p0;
    if fase>=4
        ancla=pf;
    end
    e=ancla-p;
    % Reacción equivalente del apoyo bloqueado, limitada por los BFK458.
    f=850*(cab.'*e(1:2))-180*(cab.'*v(1:2));
    fy=850*(lat.'*e(1:2))-180*(lat.'*v(1:2));
    mz=170*e(3)-35*v(3);
    par_freno=min(max(r*[0.5*f-mz/b;0.5*f+mz/b],-3.2),3.2);
    fuerza=cab*(sum(par_freno)/r)+lat*fy;
    giro=b*(par_freno(2)-par_freno(1))/(2*r);
end
accion=[fuerza;giro];
end
