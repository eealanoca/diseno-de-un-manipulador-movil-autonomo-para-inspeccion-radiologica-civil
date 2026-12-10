function [R,bms,fusible,dosis,electronico] = logica_proteccion_e02(i,cfg,xcur,tc)
% Retardos e integración tiempo-corriente a la cadencia del muestreador.
persistent larga corta D B F
if isempty(larga)
    larga=0; corta=0; D=0; B=false; F=false;
end
dt=cfg(1);
I=abs(i);
if cfg(2)>0
    if I>=cfg(3), larga=larga+dt; else, larga=0; end
    if I>=cfg(4), corta=corta+dt; else, corta=0; end
    B=B || larga>=cfg(5) || corta>=cfg(6);
end
n=I/cfg(7);
if ~B && n>=xcur(1)
    t=tc(end);
    for k=1:(numel(xcur)-1)
        if n>=xcur(k) && n<xcur(k+1)
            f=log(n/xcur(k))/log(xcur(k+1)/xcur(k));
            t=exp(log(tc(k))+f*log(tc(k+1)/tc(k)));
        end
    end
    D=D+dt/t;
elseif ~F
    D=D*exp(-dt/cfg(9));
end
F=F || D>=1;
R=cfg(8);
if B || F, R=1e6; end
bms=double(B && cfg(2)==1); electronico=double(B && cfg(2)==2); fusible=double(F); dosis=min(D,1.5);
end
