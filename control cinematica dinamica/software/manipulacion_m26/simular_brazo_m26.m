function resumen=simular_brazo_m26(carpeta,piloto)
% Simscape Multibody con base anclada y el URDF dinámico de AETHER M25.
if nargin<2, piloto=false; end
carpeta=char(java.io.File(carpeta).getCanonicalPath());
referencias=readtable(fullfile(carpeta,'referencias_brazo.csv'));
t=referencias.t_s;
q=referencias{:,compose("q%d_rad",1:6)};
vel=referencias{:,compose("qd%d_rad_s",1:6)};
acel=referencias{:,compose("qdd%d_rad_s2",1:6)};
if piloto
    e=t<=1;
    t=t(e); q=q(e,:); vel=vel(e,:); acel=acel(e,:);
end
urdf=fullfile(carpeta,'aether_brazo_m26.urdf');
robot=importrobot(urdf,'DataFormat','row');
carga=robot.getBody('portacarga').Mass;
assert(abs(carga-2)<1e-12,'La masa al TCP debe ser 2 kg.');
load_system('simulink'); load_system('nesl_utility'); load_system('sm_lib');
modelo='aether_brazo_m26_multibody';
if bdIsLoaded(modelo), close_system(modelo,0); end
smimport(urdf,'ModelName',modelo);
cerrar=onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
entorno=get_param(modelo,'ModelWorkspace');
for k=1:6
    junta=sprintf('%s/j%d',modelo,k);
    set_param(junta,'PositionTargetSpecify','off','TorqueActuationMode','ComputedTorque', ...
        'MotionActuationMode','InputMotion','SensePosition','on','SenseVelocity','on','SenseTorqueForce','on');
    z=345+165*k;
    actuacion=add_block(['nesl_utility/Simulink-PS' newline 'Converter'], ...
        [modelo '/Actuacion J' num2str(k)],'Unit','rad', ...
        'FilteringAndDerivatives','provide','UdotUserProvided','2','Position',[155 z 240 z+83]);
    orden=[q(:,k) vel(:,k) acel(:,k)];
    for j=1:3
        variable=sprintf('referencia_%d_%d',k,j);
        assignin(entorno,variable,[t orden(:,j)]);
        from=add_block('simulink/Sources/From Workspace',[modelo '/' variable], ...
            'VariableName',variable,'SampleTime','0','Interpolate','on', ...
            'OutputAfterFinalValue','Holding final value','Position',[20 z+32*j-26 116 z+32*j-4]);
        enlazar(modelo,from,'Outport',1,actuacion,'Inport',j);
    end
    enlazar(modelo,actuacion,'RConn',1,junta,'LConn',2);
    registrar(modelo,junta,2,sprintf('q_%d',k),'rad',z);
    registrar(modelo,junta,3,sprintf('qd_%d',k),'rad/s',z+50);
    registrar(modelo,junta,4,sprintf('tau_%d',k),'N*m',z+100);
end
set_param(modelo,'StopTime',num2str(t(end),17),'Solver','ode15s','MaxStep','.006', ...
    'RelTol','2e-6','AbsTol','1e-8','ReturnWorkspaceOutputs','on');
if ~piloto
    save_system(modelo,fullfile(carpeta,[modelo '.slx']));
end
fprintf('Comienza Simscape con %d muestras de referencia.\n',numel(t));
s=sim(modelo);
qmed=zeros(size(q)); velmed=qmed; par=qmed;
for i=1:6
    qmed(:,i)=leer_senal(s.get(sprintf('q_%d',i)),t);
    velmed(:,i)=leer_senal(s.get(sprintf('qd_%d',i)),t);
    par(:,i)=leer_senal(s.get(sprintf('tau_%d',i)),t);
end
error=max(abs(qmed-q),[],1);
[pico_error,indices_error]=max(abs(qmed-q),[],1);
resumen=struct('version',version,'piloto',logical(piloto),'duracion_s',t(end), ...
    'muestras',numel(t),'error_max_juntas_rad',pico_error,'t_error_maximo_s',t(indices_error), ...
    'pico_par_Nm',max(abs(par),[],1), ...
    'pico_velocidad_rad_s',max(abs(velmed),[],1),'modelo',[modelo '.slx'], ...
    'masa_tcp_kg',carga,'metodo','Movimiento prescrito, par de reacción y posición medidas.');
disp(resumen)
if ~piloto
    nombres=["t_s",compose("q%d_rad",1:6),compose("qd%d_rad_s",1:6),compose("tau%d_Nm",1:6)];
    writetable(array2table([t qmed velmed par],'VariableNames',cellstr(nombres)), ...
        fullfile(carpeta,'multibody_brazo.csv'));
    f=fopen(fullfile(carpeta,'multibody_brazo.json'),'w');
    fprintf(f,'%s\n',jsonencode(resumen,PrettyPrint=true));
    fclose(f);
end
assert(all(isfinite(par),'all') && max(error)<.002, 'Cotejo articular falló.');
end

function enlazar(modelo,a,ta,ia,b,tb,ib)
pa=get_param(a,'PortHandles'); pb=get_param(b,'PortHandles');
add_line(modelo,pa.(ta)(ia),pb.(tb)(ib),'autorouting','on');
end

function registrar(modelo,bloque,puerto,nombre,unidad,z)
conv=add_block(['nesl_utility/PS-Simulink' newline 'Converter'],[modelo '/' nombre ' SI'], ...
    'Unit',unidad,'Position',[1820 z 1900 z+25]);
sumidero=add_block('simulink/Sinks/To Workspace',[modelo '/' nombre], ...
    'VariableName',nombre,'SaveFormat','Timeseries','Position',[1920 z 2040 z+25]);
enlazar(modelo,bloque,'RConn',puerto,conv,'LConn',1);
enlazar(modelo,conv,'Outport',1,sumidero,'Inport',1);
end

function y=leer_senal(serie,t)
[ti,indices]=unique(serie.Time,'last');
y=interp1(ti,serie.Data(indices),t,'linear','extrap');
end
