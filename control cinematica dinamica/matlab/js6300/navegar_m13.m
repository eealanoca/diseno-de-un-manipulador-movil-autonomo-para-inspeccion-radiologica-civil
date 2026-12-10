function [cmd,fin] = navegar_m13(u,obj,ruta,limite)
%#codegen
% Ruta espacial. La pose de salida depende de sensores y odometría recibidos.
persistent k comienzo espera oculta detenido inspeccion vAnterior girandoFinal
if isempty(k)
    k = 1;
    comienzo = u(1);
    espera = 0;
    oculta = 0;
    detenido = 0;
    inspeccion = false;
    vAnterior = 0;
    girandoFinal = false;
end
t = u(1);
d = u(7:97);
v = 0;
w = 0;
fase = 1;
rango = 4.0;
frente = 4.0;
dmin = .43;
giroMax = .63;
dt = .20;
validos = isfinite(d) & d>.12 & d<=4;
d(~validos) = 4;
for j = 39:53
    frente = min(frente,d(j));
end
if u(5)>.32 || u(5)<0
    frente = 0;
    detenido = detenido+dt;
end
if k>size(ruta,1)
    fase = 8;
elseif k==4 && norm(ruta(k,1:2)'-u(2:3))<.028
    fase = 2;
    error = angulo(pi-u(4));
    validoRGB = obj(2)>0 && u(6)>=0 && u(6)<.43;
    if ~inspeccion && abs(error)>.075
        w = acotar(2.2*error,giroMax);
    else
        inspeccion = true;
        fase = 3;
        if validoRGB
            oculta = 0;
            j = max(7,min(85,46+round(obj(1)/(pi/108))));
            candidatos = sort(d(j-5:j+5));
            rango = candidatos(6);
            w = acotar(1.6*obj(1),.21);
            respaldo = sum(candidatos>=.55 & candidatos<1.21);
            if respaldo>=5 && u(5)<=.32
                if abs(obj(1))<.055
                    v = max(0,min(.105, .60*(rango-1.01)));
                    if rango<=1.080
                        v = 0;
                        if abs(obj(1))<.026
                            w = 0;
                            espera = espera+dt;
                        else
                            espera = 0;
                        end
                    else
                        espera = 0;
                    end
                end
                if abs(obj(1))>=.055, espera = 0; end
                if espera>=2.0-1e-9
                    fase = 4;
                    k = k+1;
                    v = 0;
                    w = 0;
                end
            else
                espera = 0;
            end
        else
            espera = 0;
            oculta = oculta+dt;
            w = acotar(1.2*angulo(pi+.12*sin(oculta*1.5)-u(4)),.17);
            if oculta>=6
                fase = 10;
                w = 0;
            end
        end
    end
else
    if k>4, fase = 5; end
    ex = ruta(k,1)-u(2);
    ey = ruta(k,2)-u(3);
    rho = hypot(ex,ey);
    tol = .024;
    if k==size(ruta,1)
        tol = .013;
        if numel(limite)>1
            tol = limite(2);
            girandoFinal = girandoFinal || rho<tol;
        end
    end
    if rho<tol || girandoFinal
        if k==size(ruta,1)
            psiMeta = ruta(k,3);
            error = angulo(psiMeta-u(4));
            w = acotar(2.2*error,giroMax);
            if abs(error)<.025
                if ~girandoFinal || rho<limite(3)
                    k = k+1;
                    fase = 8;
                    w = 0;
                else
                    axial = ex*cos(psiMeta)+ey*sin(psiMeta);
                    if rho<.050 && abs(axial)>.003
                        v = acotar(1.8*axial,.035);
                    else
                        girandoFinal = false;
                    end
                end
            end
        else
            k = k+1;
        end
    else
        error = angulo(atan2(ey,ex)-u(4));
        w = acotar(2.8*error,giroMax);
        if abs(error)<.23
            v = min(.46,.88*rho)*max(0,1-abs(error)/.29);
            if frente<=dmin+.035
                v = 0;
                detenido = detenido+dt;
            else
                v = min(v, .92*(frente-dmin));
                detenido = 0;
            end
        else
            detenido = 0;
        end
    end
end
if frente<=dmin
    v = 0;
end
if detenido>=2.4
    fase = 9;
end
if t-comienzo>=limite(1)-.40 && fase<8
    fase = 11;
end
if fase>=8
    v = 0;
    w = 0;
end
v = min(v,vAnterior+.55*dt);
vAnterior = v;
cmd = [t;v;w;fase;obj(2);obj(3);frente;rango];
fin = fase>=8;
end

function q = angulo(q)
q = atan2(sin(q), cos(q));
end

function v = acotar(v,b)
v = max(-b,min(b,v));
end
