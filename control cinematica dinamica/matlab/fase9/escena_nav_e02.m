function u=escena_nav_e02(p,t,caso)
% p=[x,y,psi,v,w]. Instrumentos virtuales con pérdida selectiva y latencia.
r=.05753207899349695; b=.348; dt=.02;
u=zeros(16,1);
u(1)=dt; u(2)=(p(4)-b/2*p(5))/r; u(3)=(p(4)+b/2*p(5))/r;
u(4)=p(5)+.001*sin(2*t);
u(5:6)=[6;5]; u(7:10)=[.075;.100;.012;.020];
u(11:12)=[2;.16];
u(13:15)=1; u(16)=double(t<dt/2);
if caso==1 && t>=2 && t<4.1
    u(5)=max(.02,(1.08-p(1)) / max(cos(p(3)),.6));
end
if caso==1 && t>=5.2 && t<6.1
    u(6)=.19;
end
if caso==2
    if t>=2 && t<2.58, u(7)=.45; end
    if t>=3 && t<3.56, u(8)=.65; end
    if t>=4.2 && t<4.60, u(9)=.20; end
    if t>=5.2 && t<5.52, u(10)=.35; end
    if t>=6.4 && t<6.8, u(13)=0; end
    if t>=7.4 && t<7.8, u(14)=0; end
    if t>=8.2 && t<8.8, u(15)=0; end
    if abs(t-9.3)<dt/3, u(16)=1; end
end
end
