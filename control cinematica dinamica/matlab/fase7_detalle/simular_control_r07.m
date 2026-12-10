function resultado = simular_control_r07(salida)
% Seguimiento angular por par. La planta se importa del URDF R07.
salida=char(java.io.File(salida).getCanonicalPath());
carpeta=fullfile(salida,'urdf');
anterior=pwd;
cd(carpeta);
volver=onCleanup(@() cd(anterior)); %#ok<NASGU>
param=leer(fullfile(carpeta,'urdf_parametros_r07.json'));
archivo='aether_r07.urdf';
robot=importrobot(archivo,'DataFormat','row','MeshPath',carpeta);
robot.Gravity=[0 0 -9.80665];
assert(numel(homeConfiguration(robot))==6);
config=leer(fullfile(salida,'configuracion_cad.json'));
limites=config.dimensionamiento.pares_catalogo_Nm(:).';
datos=readtable(fullfile(salida,'trayectoria_r07.csv'));
espacial=readtable(fullfile(salida,'orientacion_r07.csv'));
escala_t=1.0125;
[t,qref,vref,aref,parff,inercias,punto]=referencia(robot,datos,escala_t,1);
[ts,qs,vs,as,pars,Is]=referencia(robot,espacial,1,0);
inercias=max(inercias,Is);
wn=8; zeta=1;
kp=inercias*wn^2;
kd=inercias*2*zeta*wn;
tfin=t(end);
pulso=[.50 .53 .61 .64]*datos.t_s(end)*escala_t;
par_pulso=[0 -2 0 0 0 0];
modelo='aether_control_r07';
if bdIsLoaded(modelo), close_system(modelo,0); end
nombre_importado='aether_planta_importada';
smimport(archivo,'ModelName',nombre_importado);
new_system(modelo);
cerrar=onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
planta=[modelo '/Planta URDF R07'];
subsystem(planta,[655 103 835 279],'green');
Simulink.BlockDiagram.copyContentsToSubsystem(nombre_importado,planta);
close_system(nombre_importado,0);
load_system('simulink'); load_system('nesl_utility');
construir_planta(planta);

ref=[modelo '/Referencia DH'];
subsystem(ref,[55 103 205 240],'cyan');
nombres={'q_ref','qd_ref','par_id'};
for i=1:numel(nombres)
    y=40+72*(i-1);
    fuente=agregar('Sources/From Workspace',ref,nombres{i},[35 y 170 y+30], ...
        'VariableName',['serie_' nombres{i}],'SampleTime','0','Interpolate','on');
    puerto=agregar('Sinks/Out1',ref,['Salida ' nombres{i}],[230 y+6 260 y+24],'Port',num2str(i));
    enlazar(ref,fuente,'Outport',1,puerto,'Inport',1);
end

control=[modelo '/Control articular por par'];
subsystem(control,[302 98 484 254],'yellow');
construir_control(control);
pert=agregar('Sources/From Workspace',modelo,'Par externo J2',[315 328 485 364], ...
    'VariableName','serie_perturbacion','SampleTime','0','Interpolate','on');
suma=agregar('Math Operations/Sum',modelo,'Suma de pares',[552 162 576 196],'Inputs','++');
set_param(suma,'IconShape','rectangular');
for i=1:3
    enlazar(modelo,ref,'Outport',i,control,'Inport',i);
end
enlazar(modelo,control,'Outport',1,suma,'Inport',1);
enlazar(modelo,pert,'Outport',1,suma,'Inport',2);
enlazar(modelo,suma,'Outport',1,planta,'Inport',1);
for i=1:2
    enlazar(modelo,planta,'Outport',i,control,'Inport',i+3);
end
registrar(modelo,planta,1,'q_real',[916 113 1010 143]);
registrar(modelo,planta,2,'qd_real',[916 173 1010 203]);
registrar(modelo,planta,3,'qdd_real',[916 226 1010 256]);
registrar(modelo,planta,4,'par_junta',[916 279 1010 309]);
registrar(modelo,control,1,'par_motor',[540 84 627 108]);
puertos_suma=get_param(suma,'PortHandles');
set_param(puertos_suma.Outport(1),'DataLogging','on','DataLoggingNameMode','Custom', ...
    'DataLoggingName','par_aplicado');

env=get_param(modelo,'ModelWorkspace');
asignar_referencia(env,t,qref,vref,parff);
assignin(env,'Kp',kp); assignin(env,'Kd',kd); assignin(env,'limites_par',limites);
asignar_perturbacion(env,tfin,pulso,zeros(1,6));
set_param(modelo,'StopTime',num2str(tfin,17),'Solver','ode15s', ...
    'MaxStep','0.01','RelTol','1e-6','AbsTol','1e-8','ReturnWorkspaceOutputs','on','SignalLogging','on');
save_system(modelo,fullfile(carpeta,[modelo '.slx']));
exportar_diagramas_control_r07(salida);
nombres_caso={'nominal','par_externo_j2'};
for i=1:numel(nombres_caso)
    asignar_perturbacion(env,tfin,pulso,(i-1)*par_pulso);
    s=sim(modelo);
    resumen(i)=evaluar(robot,salida,nombres_caso{i},t,qref,vref,aref,parff,s,limites); %#ok<AGROW>
    disp(resumen(i));
end
asignar_referencia(env,ts,qs,vs,pars);
asignar_perturbacion(env,ts(end),[.50 .53 .61 .64]*ts(end),zeros(1,6));
set_param(modelo,'StopTime',num2str(ts(end),17));
s=sim(modelo);
resumen(3)=evaluar(robot,salida,'orientacion',ts,qs,vs,as,pars,s,limites);
disp(resumen(3));
assert(resumen(1).error_TCP_pico_mm<2 && resumen(2).error_TCP_final_mm<2, ...
    'El seguimiento supera la tolerancia de verificacion del banco.');
assert(resumen(3).error_TCP_pico_mm<2 && max([resumen.velocidad_pico_rad_s])<=config.velocidad_articular_r05_rad_s);
resultado=struct('revision',param.revision,'sha256_cad',param.sha256_cad, ...
    'sha256_urdf',param.sha256_urdf,'version_matlab',version,'modelo',['urdf/' modelo '.slx'], ...
    'duracion_referencia_s',datos.t_s(end),'factor_temporal_control',escala_t, ...
    'duracion_referencia_control_s',datos.t_s(end)*escala_t,'duracion_simulada_s',tfin, ...
    'velocidad_referencia_max_rad_s',max(abs(vref),[],'all'), ...
    'muestras_nodos',height(datos),'muestras_simulacion',numel(t), ...
    'omega_n_rad_s',wn,'zeta',zeta,'inercia_max_kg_m2',inercias,'Kp_Nm_rad',kp, ...
    'Kd_Nm_s_rad',kd,'limites_Nm',limites,'par_externo_Nm',par_pulso, ...
    'transiciones_par_externo_s',pulso,'punto_dinamico',punto,'casos',resumen);
archivo_json=fopen(fullfile(salida,'control_r07.json'),'w');
assert(archivo_json>=0);
fprintf(archivo_json,'%s\n',jsonencode(resultado,PrettyPrint=true));
fclose(archivo_json);

end

function [t,q,v,a,tau,maximas,punto]=referencia(robot,datos,escala,asentamiento)
qn=datos{:,compose('q%d_rad',1:6)};
vn=datos{:,compose('qd%d_rad_s',1:6)}/escala;
an=datos{:,compose('qdd%d_rad_s2',1:6)}/escala^2;
hitos=datos.t_s*escala;
fin=hitos(end);
t=[linspace(0,fin,ceil(fin/0.01)+1)'; fin+(1:100*asentamiento)'/100];
if asentamiento
    vn([1 end],:)=0;
    an([1 end],:)=0;
end
[q,v,a]=quinticpolytraj(qn.',hitos,min(t,fin), ...
    'VelocityBoundaryCondition',vn.','AccelerationBoundaryCondition',an.');
q=q.'; v=v.'; a=a.';
tau=zeros(size(q)); maximas=zeros(1,size(q,2));
for i=1:size(q,1)
    tau(i,:)=inverseDynamics(robot,q(i,:),v(i,:),a(i,:));
    maximas=max(maximas,diag(massMatrix(robot,q(i,:))).');
end
[~,indice]=max(abs(tau(:,2)));
M=massMatrix(robot,q(indice,:));
g=gravityTorque(robot,q(indice,:));
c=velocityProduct(robot,q(indice,:),v(indice,:));
punto=struct('t_s',t(indice),'q_rad',q(indice,:),'qd_rad_s',v(indice,:), ...
    'qdd_rad_s2',a(indice,:),'M_fila_J2',M(2,:),'inercia_J2_Nm',M(2,:)*a(indice,:).', ...
    'gravedad_J2_Nm',g(2),'velocidad_J2_Nm',c(2),'par_J2_Nm',tau(indice,2));
assert(abs(punto.inercia_J2_Nm+c(2)+g(2)-tau(indice,2))<1e-8);
end

function construir_planta(p)
entrada=agregar('Sources/In1',p,'Par aplicado',[20 96 52 120]);
repartir=agregar('Signal Routing/Demux',p,'Par por junta',[95 65 104 355],'Outputs','6');
enlazar(p,entrada,'Outport',1,repartir,'Inport',1);
canales={'Posición','Velocidad','Aceleración','Par de actuación'};
unidades={'rad','rad/s','rad/s^2','N*m'};
paquetes=zeros(1,numel(canales));
for k=1:numel(canales)
    y=350+172*(k-1);
    paquetes(k)=agregar('Signal Routing/Mux',p,[canales{k} ' por junta'],[1930 y 1940 y+116],'Inputs','6');
    sensor=agregar('Sinks/Out1',p,[canales{k} ' en planta'],[2030 y+46 2060 y+70],'Port',num2str(k));
    enlazar(p,paquetes(k),'Outport',1,sensor,'Inport',1);
end
for i=1:6
    j=[p '/j' num2str(i)];
    set_param(j,'TorqueActuationMode','InputTorque','MotionActuationMode','ComputedMotion', ...
        'PositionTargetSpecify','on','PositionTargetValue',sprintf('q_inicial(%d)',i),'PositionTargetValueUnits','rad', ...
        'VelocityTargetSpecify','on','VelocityTargetValue',sprintf('v_inicial(%d)',i),'VelocityTargetValueUnits','rad/s', ...
        'SensePosition','on','SenseVelocity','on','SenseAcceleration','on','SenseTorqueForce','on');
    caja=get_param(j,'Position');
    x=caja(1); y=caja(2);
    par=convertidor(p,'Simulink-PS',['Par J' num2str(i)],'N*m',[x-75 y+76 x-38 y+101]);
    enlazar(p,repartir,'Outport',i,par,'Inport',1);
    enlazar(p,par,'RConn',1,j,'LConn',2);
    for k=1:numel(canales)
        alto=y+117+34*(k-1);
        sensor=convertidor(p,'PS-Simulink',[canales{k} ' J' num2str(i)],unidades{k},[x+34 alto x+69 alto+25]);
        enlazar(p,j,'RConn',k+1,sensor,'LConn',1);
        enlazar(p,sensor,'Outport',1,paquetes(k),'Inport',i);
    end
end
end

function construir_control(c)
nombres={'q_ref','qd_ref','par_id','q_real','qd_real'};
ys=[53 133 220 92 172];
for i=1:5
    entrada{i}=agregar('Sources/In1',c,nombres{i},[28 ys(i) 104 ys(i)+18],'Port',num2str(i)); %#ok<AGROW>
end
for i=1:2
    y=70+80*(i-1);
    error_q=agregar('Math Operations/Sum',c,['Error ' nombres{i}],[185 y 211 y+32],'Inputs','+-','IconShape','rectangular');
    variables={'Kp','Kd'};
    ganancia(i)=agregar('Math Operations/Gain',c,variables{i},[270 y 332 y+32], ...
        'Gain',variables{i},'Multiplication','Element-wise(K.*u)');
    enlazar(c,entrada{i},'Outport',1,error_q,'Inport',1);
    enlazar(c,entrada{i+3},'Outport',1,error_q,'Inport',2);
    enlazar(c,error_q,'Outport',1,ganancia(i),'Inport',1);
end
sumador=agregar('Math Operations/Sum',c,'Par solicitado',[407 105 438 174], ...
    'Inputs','+++','IconShape','rectangular');
saturacion=agregar('Discontinuities/Saturation',c,'Limites de par',[483 119 554 161], ...
    'UpperLimit','limites_par','LowerLimit','-limites_par');
salida=agregar('Sinks/Out1',c,'Par del motor',[605 132 684 150]);
for i=1:2
    enlazar(c,ganancia(i),'Outport',1,sumador,'Inport',i);
end
enlazar(c,entrada{3},'Outport',1,sumador,'Inport',3);
enlazar(c,sumador,'Outport',1,saturacion,'Inport',1);
enlazar(c,saturacion,'Outport',1,salida,'Inport',1);
end

function evaluar_traza = evaluar(robot,salida,nombre,t,qref,vref,a,parff,s,limites)
q=interpolar(s.q_real,t);
qd=interpolar(s.qd_real,t);
qdd=interpolar(s.qdd_real,t);
par=interpolar(s.par_motor,t);
par_junta=interpolar(s.par_junta,t);
par_aplicado=interpolar(s.logsout.getElement('par_aplicado').Values,t);
residuo_par=max(abs(par_junta-par_aplicado),[],'all');
residuo_vel=max(abs(qd-qd(1,:)-cumtrapz(t,qdd)),[],'all');
assert(residuo_par<1e-6,'El par medido difiere del par aplicado: %.6g N*m.',residuo_par);
assert(residuo_vel<5e-3,'La aceleración medida no concuerda con la velocidad: %.6g rad/s.',residuo_vel);
p=zeros(numel(t),3); pd=p; errrot=zeros(numel(t),1);
for i=1:numel(t)
    T=getTransform(robot,q(i,:),'tool0','base_link');
    D=getTransform(robot,qref(i,:),'tool0','base_link');
    p(i,:)=T(1:3,4).'; pd(i,:)=D(1:3,4).';
    R=T(1:3,1:3).'*D(1:3,1:3);
    errrot(i)=atan2(norm([R(3,2)-R(2,3) R(1,3)-R(3,1) R(2,1)-R(1,2)])/2,(trace(R)-1)/2);
end
e=1000*vecnorm(p-pd,2,2);
eq=abs(q-qref);
assert(all(abs(par)<=limites+1e-8,'all') && norm(q(1,:)-qref(1,:))<1e-9);
evaluar_traza=struct('id',nombre,'error_articular_pico_deg',max(rad2deg(eq),[],1), ...
    'error_posicion_pico_rad',max(eq,[],1),'error_velocidad_pico_rad_s',max(abs(qd-vref),[],1), ...
    'error_aceleracion_pico_rad_s2',max(abs(qdd-a),[],1),'error_par_pico_Nm',max(abs(par_junta-parff),[],1), ...
    'residuo_par_medido_Nm',residuo_par,'residuo_integracion_velocidad_rad_s',residuo_vel, ...
    'error_TCP_pico_mm',max(e),'error_TCP_rms_mm',sqrt(trapz(t,e.^2)/(t(end)-t(1))), ...
    'error_TCP_final_mm',e(end),'error_orientacion_pico_deg',rad2deg(max(errrot)), ...
    'par_pico_Nm',max(abs(par),[],1),'velocidad_pico_rad_s',max(abs(qd),[],1), ...
    'muestras_saturadas',sum(any(abs(par)>=limites-1e-6,2)));
columnas=["t_s",compose("ref_q%d_rad",1:6),compose("q%d_rad",1:6),compose("ref_qd%d_rad_s",1:6), ...
    compose("qd%d_rad_s",1:6),compose("ref_qdd%d_rad_s2",1:6),compose("qdd%d_rad_s2",1:6), ...
    compose("par_id%d_Nm",1:6),compose("par_motor%d_Nm",1:6), ...
    compose("par_aplicado%d_Nm",1:6),compose("par_junta%d_Nm",1:6), ...
    ["ref_x_m","ref_y_m","ref_z_m","x_m","y_m","z_m","error_TCP_mm","error_orientacion_rad"]];
tabla=array2table([t qref q vref qd a qdd parff par par_aplicado par_junta pd p e errrot],'VariableNames',columnas);
writetable(tabla,fullfile(salida,['control_' nombre '_r07.csv']));
end

function asignar_perturbacion(env,tfin,p,par)
serie=[[0;p(:);tfin] [0;0;1;1;0;0]*par];
assignin(env,'serie_perturbacion',serie);
end

function asignar_referencia(env,t,q,v,par)
assignin(env,'serie_q_ref',[t q]);
assignin(env,'serie_qd_ref',[t v]);
assignin(env,'serie_par_id',[t par]);
assignin(env,'q_inicial',q(1,:));
assignin(env,'v_inicial',v(1,:));
end

function datos=leer(archivo)
datos=jsondecode(fileread(archivo));
end

function valores=interpolar(s,t)
[tiempos,idx]=unique(s.Time,'last');
valores=interp1(tiempos,s.Data(idx,:),t,'linear');
end

function h=agregar(libreria,sistema,id,pos,varargin)
h=add_block(['simulink/' libreria],[sistema '/' id],'Position',pos,varargin{:});
end

function subsystem(s,pos,color)
add_block('built-in/Subsystem',s,'Position',pos,'BackgroundColor',color);
Simulink.SubSystem.deleteContents(s);
end

function h=convertidor(p,tipo,nombre,unidad,pos)
h=add_block(['nesl_utility/' tipo newline 'Converter'],[p '/' nombre],'Unit',unidad,'Position',pos);
end

function registrar(modelo,b,puerto,nombre,pos)
registro=agregar('Sinks/To Workspace',modelo,nombre,pos, ...
    'VariableName',nombre,'SaveFormat','Timeseries');
enlazar(modelo,b,'Outport',puerto,registro,'Inport',1);
end

function enlazar(s,a,ta,ia,b,tb,ib)
pa=get_param(a,'PortHandles'); pb=get_param(b,'PortHandles');
add_line(s,pa.(ta)(ia),pb.(tb)(ib),'autorouting','on');
end
