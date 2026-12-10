function resumen = simular_coordinado_e01(revision)
% Planta 6R + base planar conectadas físicamente en Simscape Multibody.
carpeta=fileparts(mfilename('fullpath'));
sistema=fileparts(fileparts(carpeta));
raiz=fileparts(sistema);
pot=fullfile(raiz,'mechanical system','estudios','fase8_potencia');
if nargin==0, revision="E01"; end
est=fullfile(sistema,'estudios','fase8_coordinado');
r07=fullfile(raiz,'build','retencion_r07');
p=leer(fullfile(raiz,'mechanical system','cad','orugas6r','potencia_r07.json'));
cad=leer(fullfile(pot,'integracion_potencia.json'));
fis=leer(fullfile(r07,'propiedades_r07.json'));
tr=leer(fullfile(r07,'transporte_r07.json'));
cr=leer(fullfile(r07,'control_r07.json'));
assert(strcmp(cad.revision,p.revision));
[urdf_dir,~,~]=fileparts(fullfile(pot,'urdf','aether_r07_e01.urdf'));
archivo=fullfile(urdf_dir,'aether_r07_e01.urdf');
modelo='aether_coordinado_e01';
codigo_archivo='e01';
if revision=="E02"
    pot=fullfile(raiz,'mechanical system','estudios','fase9_e02');
    nuevo=leer(fullfile(pot,'montaje_e02.json'));
    cad.base=nuevo.masa_base;
    cad.revision=nuevo.revision;
    cad.sha256_urdf=nuevo.urdf_sha256;
    p.revision=nuevo.revision;
    urdf_dir=fullfile(pot,'urdf');
    archivo=fullfile(urdf_dir,'aether_r07_e02.urdf');
    est=fullfile(sistema,'estudios','fase9_e02');
    modelo='aether_coordinado_e02';
    codigo_archivo='e02';
end
anterior=pwd;
cd(urdf_dir);
retorno=onCleanup(@() cd(anterior)); %#ok<NASGU>
robot=importrobot(archivo,'DataFormat','row','MeshPath',urdf_dir);
robot.Gravity=[0 0 -9.80665];
assert(abs(robot.getBody('portacarga').Mass-p.coordinado.carga_kg)<1e-10);
dato=readtable(fullfile(r07,'control_nominal_r07.csv'));
[t,refs,fase,qstow,dq] = referencias(dato,p.coordinado);
qini=refs(1,1:6);
tau=zeros(numel(t),6);
for k=1:numel(t)
    tau(k,:)=inverseDynamics(robot,refs(k,1:6),refs(k,7:12),dq(k,:));
end
fprintf('Referencias listas (%d nodos).\n',numel(t));
m=tr.masa_estiba_kg+(cad.base.masa-cad.base_original.masa);
iz=tr.inercia_z_kg_m2+(cad.base.inercia(3,3)-cad.base_original.inercia(3,3));
r=fis.ejes_oruga.radio_m; b=fis.ejes_oruga.via_m;
cfg=[m;iz;r;b;tr.coef_rodadura;qstow(:);gravityTorque(robot,qstow).';qini(:); ...
    gravityTorque(robot,qini).';zeros(3,1);refs(end,13:15).'; ...
    p.coordinado.umbral_q_estiba_rad;p.coordinado.umbral_vel_base_m_s;p.coordinado.umbral_w_base_rad_s; ...
    tr.coef_lateral_giro;fis.ejes_oruga.entre_centros_m];

cargar=load_system(fullfile(r07,'urdf','aether_control_r07.slx'));
origen=get_param(cargar,'Name');
if bdIsLoaded(modelo), close_system(modelo,0); end
importado='aether_e01_importado';
if bdIsLoaded(importado), close_system(importado,0); end
load_system('simulink'); load_system('sm_lib'); load_system('nesl_utility');
smimport(archivo,'ModelName',importado);
new_system(modelo);
cerrar=onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
planta=crear('simulink/Ports & Subsystems/Subsystem',modelo,'Planta movil URDF',[670 97 865 312]);
planta=getfullname(planta);
Simulink.SubSystem.deleteContents(planta);
Simulink.BlockDiagram.copyContentsToSubsystem(importado,planta);
close_system(importado,0);
fprintf('URDF importado. Construyendo planta conectada.\n');
preparar_planta(planta);
control=crear([origen '/Control articular por par'],modelo,'Control de seis juntas',[464 108 608 249]);
ref=crear('simulink/Sources/From Workspace',modelo,'Trayectorias y fases',[35 111 151 151], ...
    'VariableName','serie_coordinada','Interpolate','on','SampleTime','0');
sep=crear('simulink/Signal Routing/Demux',modelo,'Referencias',[174 90 185 299],'Outputs','[6,6,6,3,3,3,1]');
cfg_b=crear('simulink/Sources/Constant',modelo,'Datos CAD y umbrales',[42 337 153 373],'Value','cfg');
c=crear('simulink/User-Defined Functions/MATLAB Function',modelo,'Modos y traccion diferencial',[244 92 410 375]);
chart=find(sfroot,'-isa','Stateflow.EMChart','Path',getfullname(c));
chart.Script=fileread(fullfile(carpeta,'ley_coordinada_e01.m'));
cable(modelo,ref,'Outport',1,sep,'Inport',1);
for i=1:7
    cable(modelo,sep,'Outport',i,c,'Inport',i);
end
for i=1:4
    cable(modelo,planta,'Outport',i,c,'Inport',i+7);
end
cable(modelo,cfg_b,'Outport',1,c,'Inport',12);
cable(modelo,c,'Outport',1,planta,'Inport',2);
for j=1:3
    cable(modelo,c,'Outport',j+2,control,'Inport',j);
end
for j=1:2
    cable(modelo,planta,'Outport',j,control,'Inport',j+3);
end
cable(modelo,control,'Outport',1,planta,'Inport',1);
registrar(modelo,planta,1,'q_medido',[968 58 1069 86]);
registrar(modelo,planta,2,'qd_medido',[968 102 1069 130]);
registrar(modelo,planta,3,'base_medido',[968 150 1069 178]);
registrar(modelo,planta,4,'vel_base_medido',[968 196 1069 226]);
registrar(modelo,control,1,'par_brazo',[968 246 1069 276]);
registrar(modelo,c,2,'par_orugas',[968 296 1069 322]);
registrar(modelo,c,6,'permisos',[968 346 1069 374]);
env=get_param(modelo,'ModelWorkspace');
assignin(env,'Kp',cr.Kp_Nm_rad(:)); assignin(env,'Kd',cr.Kd_Nm_s_rad(:));
assignin(env,'limites_par',cr.limites_Nm(:)); assignin(env,'q_inicial',qini);
assignin(env,'cfg',cfg);
assignin(env,'serie_coordinada',[t refs(:,1:12) tau refs(:,13:end) fase]);
set_param(modelo,'StopTime',num2str(t(end),17),'Solver','ode15s','MaxStep','0.01', ...
    'RelTol','2e-6','AbsTol','1e-8','ReturnWorkspaceOutputs','on');
if ~isfolder(est), mkdir(est); end
save_system(modelo,fullfile(est,[modelo '.slx']));
fprintf('Simulando maniobra de %.2f s.\n',t(end));
s=sim(modelo);
resumen=guardar_resultados(est,t,refs,fase,s,robot,qstow,cad,p,r,b,codigo_archivo);
disp(resumen)
end

function [t,datos,fase,estiba,acelq]=referencias(d,p)
tbrazo=p.brazo_s; ta=tbrazo+p.espera_s; tb=ta+p.avance_s;
tc=tb+p.giro_s; td=tc+p.espera_s; te=td+tbrazo+p.espera_s;
t=(0:p.paso_referencia_s:te).';
esc=d.t_s(end)/tbrazo;
q=d{:,compose('ref_q%d_rad',1:6)};
v=d{:,compose('ref_qd%d_rad_s',1:6)};
a=d{:,compose('ref_qdd%d_rad_s2',1:6)};
estiba=q(1,:);
retraer=t<=tbrazo; extender=t>=td; giro=t>=tb;
local=zeros(size(t));
local(retraer)=max(0,d.t_s(end)-esc*t(retraer));
local(extender)=min(d.t_s(end),esc*(t(extender)-td));
qref=interp1(d.t_s,q,local,'pchip');
qdref=interp1(d.t_s,v,local,'pchip')*esc;
qdref(retraer,:)=-qdref(retraer,:);
acelq=interp1(d.t_s,a,local,'pchip')*esc^2;
quieto=~(retraer|extender) | local==0 | local==d.t_s(end);
qdref(quieto,:)=0; acelq(quieto,:)=0;
[x,xd,xdd]=quintica(t,ta,p.avance_s,p.avance_m);
[z,zd,zdd]=quintica(t,tb,p.giro_s,deg2rad(p.giro_deg));
y=zeros(size(t));
fase=1+(t>=tbrazo)+(t>=ta)+(t>=tc)+(t>=td)+(t>=td+tbrazo);
% El modo discreto se redondea en el controlador tras interpolar la serie.
datos=[qref qdref x y z xd y zd xdd y zdd];
end

function [x,xd,xdd]=quintica(t,t0,T,d)
u=min(max((t-t0)/T,0),1);
x=d*(10*u.^3-15*u.^4+6*u.^5);
xd=d/T*(30*u.^2-60*u.^3+30*u.^4);
xdd=d/T^2*(60*u-180*u.^2+120*u.^3);
end

function preparar_planta(p)
delete_block([p '/anclaje']);
base=crear('sm_lib/Joints/Planar Joint',p,'Contacto planar de orugas',[450 40 520 100]);
campos={'Px','Py','Rz'};
for k=1:3
    c=campos{k};
    set_param(base,[c 'TorqueActuationMode'],'InputTorque',[c 'SensePosition'],'on',[c 'SenseVelocity'],'on');
end
cable(p,[p '/world'],'RConn',1,base,'LConn',1);
cable(p,base,'RConn',1,[p '/base_link'],'LConn',1);
[src_arm,dem_arm]=entrada_vector(p,1,6,'Pares J1 a J6',140);
[src_base,dem_base]=entrada_vector(p,2,3,'Esfuerzo sobre base',43);
cable(p,src_arm,'Outport',1,dem_arm,'Inport',1);
cable(p,src_base,'Outport',1,dem_base,'Inport',1);
tipos={'rad','rad/s','m','m/s'};
mux=zeros(1,4);
for k=1:4
    y=278+152*(k-1);
    mux(k)=crear('simulink/Signal Routing/Mux',p,['Medidas ' num2str(k)],[1650 y 1665 y+100], ...
        'Inputs',num2str(6-3*(k>=3)));
    out=crear('simulink/Sinks/Out1',p,['Medidas salida ' num2str(k)],[1720 y+37 1768 y+59], ...
        'Port',num2str(k));
    cable(p,mux(k),'Outport',1,out,'Inport',1);
end
for j=1:6
    junta=[p '/j' num2str(j)];
    set_param(junta,'TorqueActuationMode','InputTorque','MotionActuationMode','ComputedMotion', ...
        'PositionTargetSpecify','on','PositionTargetValue',sprintf('q_inicial(%d)',j), ...
        'PositionTargetValueUnits','rad','SensePosition','on','SenseVelocity','on');
    pos=get_param(junta,'Position'); x=pos(1); y=pos(2);
    u=conversor(p,'Simulink-PS',['Par J' num2str(j)],'N*m',[x-75 y+73 x-30 y+96]);
    cable(p,dem_arm,'Outport',j,u,'Inport',1);
    cable(p,u,'RConn',1,junta,'LConn',2);
    for k=1:2
        yy=y+121+43*(k-1);
        medida=conversor(p,'PS-Simulink',sprintf('Articulacion %d lectura %d',j,k),tipos{k},[x+65 yy x+106 yy+24]);
        cable(p,junta,'RConn',k+1,medida,'LConn',1);
        cable(p,medida,'Outport',1,mux(k),'Inport',j);
    end
end
for j=1:3
    unidad='N'; if j==3, unidad='N*m'; end
    u=conversor(p,'Simulink-PS',['Traccion ' num2str(j)],unidad,[315 20+34*j 362 44+34*j]);
    cable(p,dem_base,'Outport',j,u,'Inport',1);
    cable(p,u,'RConn',1,base,'LConn',j+1);
    for k=1:2
        yy=37+41*(2*j+k);
        unidad=tipos{k+2}; if j==3, unidad=tipos{k}; end
        medida=conversor(p,'PS-Simulink',sprintf('Base eje %d lectura %d',j,k),unidad,[571 yy 616 yy+26]);
        cable(p,base,'RConn',1+2*(j-1)+k,medida,'LConn',1);
        cable(p,medida,'Outport',1,mux(k+2),'Inport',j);
    end
end
end

function [in,dem]=entrada_vector(p,port,n,id,y)
in=crear('simulink/Sources/In1',p,id,[20 y 79 y+24],'Port',num2str(port));
dem=crear('simulink/Signal Routing/Demux',p,[id ' canales'],[106 y 119 y+74],'Outputs',num2str(n));
end

function d=conversor(p,tipo,nombre,unidad,pos)
d=crear(['nesl_utility/' tipo newline 'Converter'],p,nombre,pos,'Unit',unidad);
end

function h=crear(libreria,p,nombre,pos,varargin)
h=add_block(libreria,[p '/' nombre],'Position',pos,'FontName','Times New Roman',varargin{:});
end

function cable(p,a,ta,ia,b,tb,ib)
pa=get_param(a,'PortHandles'); pb=get_param(b,'PortHandles');
add_line(p,pa.(ta)(ia),pb.(tb)(ib),'autorouting','on');
end

function registrar(p,b,j,nombre,pos)
s=crear('simulink/Sinks/To Workspace',p,nombre,pos,'VariableName',nombre,'SaveFormat','Timeseries');
cable(p,b,'Outport',j,s,'Inport',1);
end

function q=array(s,t)
x=squeeze(s.Data);
if size(x,1)~=numel(s.Time), x=x.'; end
[ts,sel]=unique(s.Time,'last');
q=interp1(ts,x(sel,:),t,'linear');
end

function d=leer(p)
d=jsondecode(fileread(p));
end

function informe=guardar_resultados(destino,t,ref,fase,s,robot,qstow,cad,p,r,b,codigo_archivo)
q=array(s.q_medido,t); qd=array(s.qd_medido,t); pose=array(s.base_medido,t);
vel=array(s.vel_base_medido,t); pares=array(s.par_orugas,t);
tau=array(s.par_brazo,t); permisos=array(s.permisos,t)>.5;
assert(all(isfinite([q qd pose vel pares tau]),'all'),'Datos no finitos en la planta');
activa=permisos(:,1);
assert(~any(activa & permisos(:,2)),'Se habilitaron los modos a la vez');
assert(all(max(abs(q(activa,:)-qstow),[],2) <= p.coordinado.umbral_q_estiba_rad+1e-4), ...
    'El brazo salió de la estiba durante la tracción');
ef=zeros(size(q,1),3); efref=ef;
for j=1:size(q,1)
    ef(j,:)=tcp_mundo(robot,q(j,:),pose(j,:));
    efref(j,:)=tcp_mundo(robot,ref(j,1:6),ref(j,13:15));
end
av=vel(:,1).*cos(pose(:,3))+vel(:,2).*sin(pose(:,3));
w=[av-b/2*vel(:,3) av+b/2*vel(:,3)]/r;
mecanica=[tau.*qd pares.*w];
indicador=[7.2/8.3 7/48 7/48 2.1/2.5 2.1/2.5 2.7/1.3 7.2/8.3 7.2/8.3];
perdidas=[.272 .220 .220 .50 .50 .60 .272 .272];
cuadre=[tau pares].*indicador;
dc=sum(max(mecanica,0)/.8+min(mecanica,0)*.65+perdidas.*cuadre.^2,2);
% Se incluyen pérdidas de sostenimiento de los ejes durante el traslado.
baseaux=32.1555556+16+2.4;
bar=readtable(fullfile(fileparts(destino),'fase8','balance_nominal.csv'));
p_frenos=40*activa + bar.frenos_W(1)*~activa;
P=max(dc+baseaux+p_frenos,0);
bat=p.ajuste_fuente;
pot=P/bat.eficiencia;
radicando=bat.voc_min_V^2-4*bat.resistencia_diseno_ohm*pot;
assert(all(radicando>0),'Sin equilibrio de tensión en batería');
ib=2*pot./(bat.voc_min_V+sqrt(radicando));
vb=bat.voc_min_V-bat.resistencia_diseno_ohm*ib;
errorbase=vecnorm(pose(:,1:2)-ref(:,13:14),2,2);
errortcp=vecnorm(ef-efref,2,2);
errorq=max(abs(q-ref(:,1:6)),[],2);
fin=abs(pose(end,3)-ref(end,15));
informe=struct('revision',p.revision,'version',version,'sha256_urdf',cad.sha256_urdf, ...
    'masa_carga_kg',robot.getBody('portacarga').Mass,'duracion_s',t(end), ...
    'error_base_pico_m',max(errorbase),'error_base_final_m',errorbase(end), ...
    'error_guinada_pico_deg',rad2deg(max(abs(pose(:,3)-ref(:,15)))), ...
    'error_guinada_final_deg',rad2deg(fin), ...
    'error_tcp_pico_m',max(errortcp),'error_tcp_final_m',errortcp(end), ...
    'error_junta_pico_deg',rad2deg(max(errorq)), ...
    'error_estiba_en_traccion_deg',rad2deg(max(max(abs(q(activa,:)-qstow)))), ...
    'par_orugas_pico_Nm',max(abs(pares),[],1),'par_brazo_pico_Nm',max(abs(tau),[],1), ...
    'velocidad_orugas_pico_rpm',max(abs(w),[],1)*60/(2*pi), ...
    'potencia_bus_pico_W',max(P),'energia_bus_Wh',trapz(t,P)/3600, ...
    'corriente_bateria_pico_A',max(ib),'tension_bateria_min_V',min(vb), ...
    'muestras_traccion',nnz(activa),'muestras_manipulacion_destino',nnz(permisos(:,2)&fase==5), ...
    'cotejos',struct('base',max(errorbase)<.035 && errorbase(end)<.012, ...
                     'tcp',max(errortcp)<.04 && errortcp(end)<.015, ...
                     'motor_oruga',max(abs(pares),[],'all')<=8.3+1e-10, ...
                     'coordinacion',nnz(activa)>0 && nnz(permisos(:,2)&fase==5)>0, ...
                     'fuente',min(vb)>=bat.entrada_min_V));
nombres=["t_s","fase","traccion","manipulacion","estibado","base_quieta", ...
         "ref_x_m","ref_y_m","ref_yaw_rad","x_m","y_m","yaw_rad","vx_m_s","vy_m_s","w_rad_s", ...
         "tcp_ref_x_m","tcp_ref_y_m","tcp_ref_z_m","tcp_x_m","tcp_y_m","tcp_z_m", ...
         "error_base_m","error_tcp_m","error_max_juntas_rad", ...
         "par_I_Nm","par_D_Nm","rpm_I","rpm_D","potencia_W","bateria_A","bateria_V", ...
         compose("q%d_rad",1:6),compose("ref_q%d_rad",1:6),compose("tau%d_Nm",1:6)];
datos=[t fase permisos ref(:,13:15) pose vel efref ef errorbase errortcp errorq pares w*60/(2*pi) P ib vb q ref(:,1:6) tau];
writetable(array2table(datos,'VariableNames',nombres),fullfile(destino,['maniobra_2kg_' codigo_archivo '.csv']));
writelines(jsonencode(informe,'PrettyPrint',true),fullfile(destino,['verificacion_coordinado_' codigo_archivo '.json']));
end

function p=tcp_mundo(rob,q,b)
H=getTransform(rob,q,'tool0','base_link');
x=H(1,4); y=H(2,4);
p=[b(1)+cos(b(3))*x-sin(b(3))*y b(2)+sin(b(3))*x+cos(b(3))*y H(3,4)];
end
