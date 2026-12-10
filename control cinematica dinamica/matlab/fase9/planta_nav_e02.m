function q=planta_nav_e02(p,orden)
% Planta planar discreta de navegación con límites de aceleración y giro.
dt=.02;
v=p(4)+min(max(orden(4)-p(4),-.60*dt),.60*dt);
w=p(5)+min(max(orden(5)-p(5),-1.5*dt),1.5*dt);
q=[p(1)+v*dt*cos(p(3)+w*dt/2); p(2)+v*dt*sin(p(3)+w*dt/2); p(3)+w*dt; v; w];
end
