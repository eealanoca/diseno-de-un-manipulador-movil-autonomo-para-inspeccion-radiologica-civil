function f = segmentar_m13(rgb)
%#codegen
% Centro firmado de la tarjeta bicolor y número de píxeles válidos.
W = 320;
H = 192;
p = reshape(rgb,3,W,H);
suma = zeros(2,1);
tot = zeros(2,1);
filas = zeros(2,1);
for y = 16:153
    for x = 10:W-10
        r = double(p(1,x,y));
        g = double(p(2,x,y));
        b = double(p(3,x,y));
        if g>112 && b>112 && g-r>45 && b-r>45
            idx = 1;
        elseif r>130 && b>100 && r-g>55 && b-g>35
            idx = 2;
        else
            continue
        end
        tot(idx) = tot(idx)+1;
        suma(idx) = suma(idx)+x;
        filas(idx) = filas(idx)+y;
    end
end
f = [0;0;0];
if min(tot)>=15 && max(tot)/min(tot)<=3.0
    c = suma./tot;
    y = filas./tot;
    if abs(c(1)-c(2))>=5 && abs(c(1)-c(2))<=85 && abs(y(1)-y(2))<14
        centro = mean(c);
        focal = W/(2*tan(1.186823891/2));
        f = [-atan((centro-(W+1)/2)/focal);sum(tot);centro];
    end
end
end
