function resumen = simular_brazo_integrado(carpeta, limite_t, espera_inicial)
% Genera y ejecuta el lazo articular nativo con referencia externa por ciclo.
arguments
    carpeta (1,1) string
    limite_t (1,1) double {mustBeFinite,mustBePositive} = 60
    espera_inicial (1,1) double {mustBeFinite,mustBePositive} = 300
end

carpeta = string(java.io.File(char(carpeta)).getCanonicalPath());
archivos_sesion = fullfile(carpeta,["estado_brazo.csv","referencia_brazo.csv","trafico_brazo.csv","resultado_brazo_integrado.json","listo_brazo.txt"]);
assert(~any(isfile(archivos_sesion)), 'AETHER:IntercambioExistente', ...
    'El banco requiere un directorio sin estados o registros de otra corrida.');
urdf = fullfile(carpeta,"aether_brazo_m26.urdf");
escena = jsondecode(fileread(fullfile(carpeta,"escena.json")));
q0 = escena.estiba_rad(:).';
assert(numel(q0)==6 && all(isfinite(q0)), 'La pose de estiba debe tener seis coordenadas finitas.');
raiz = fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
carpeta_original = fullfile(raiz,'control cinematica dinamica','estudios','retencion_r07');
ganancias = jsondecode(fileread(fullfile(carpeta_original,'control_r07.json')));
periodo = .02;
assert(limite_t >= periodo,'El ensayo requiere al menos un intervalo articular.');

modelo = 'aether_brazo_lazo_cerrado';
importado = 'aether_brazo_importacion_integrada';
origen_pd = 'aether_control_r07';
for n = {modelo,importado,origen_pd}
    assert(~bdIsLoaded(n{1}), 'Cierre el modelo %s antes de recrear el banco.', n{1});
end
config_anterior = Simulink.fileGenControl('getConfig');
volver_config = onCleanup(@() Simulink.fileGenControl('setConfig','config',config_anterior)); %#ok<NASGU>
cache = fullfile(carpeta,'.simulink_cache');
Simulink.fileGenControl('set','CacheFolder',cache,'CodeGenFolder',cache,'createDir',true);

load_system('simulink'); load_system('nesl_utility'); load_system('sm_lib');
load_system(fullfile(carpeta_original,'urdf',[origen_pd '.slx']));
cerrar_pd = onCleanup(@() cerrar_modelo(origen_pd)); %#ok<NASGU>
smimport(char(urdf),'ModelName',importado);
cerrar_importado = onCleanup(@() cerrar_modelo(importado)); %#ok<NASGU>
new_system(modelo);
cerrar = onCleanup(@() cerrar_modelo(modelo)); %#ok<NASGU>
entorno=get_param(modelo,'ModelWorkspace');
assignin(entorno,'ruta_sesion',char(carpeta));
assignin(entorno,'archivo_urdf',char(urdf));
assignin(entorno,'q_inicial',q0);
assignin(entorno,'v_inicial',zeros(1,6));
assignin(entorno,'periodo_articular',periodo);
assignin(entorno,'espera_planificador',espera_inicial);
assignin(entorno,'Kp',ganancias.Kp_Nm_rad(:));
assignin(entorno,'Kd',ganancias.Kd_Nm_s_rad(:));
assignin(entorno,'limites_par',ganancias.limites_Nm(:));

planta = [modelo '/Simscape Multibody URDF 6R'];
add_block('built-in/Subsystem',planta,'Position',[660 134 863 261], ...
    'BackgroundColor','green');
Simulink.SubSystem.deleteContents(planta);
Simulink.BlockDiagram.copyContentsToSubsystem(importado,planta);
construir_planta(planta);

interfaz = add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [modelo '/Intercambio con planificador en linea'],'FunctionName','intercambio_brazo_integrado', ...
    'Parameters','ruta_sesion, archivo_urdf, q_inicial, periodo_articular, espera_planificador', ...
    'Position',[164 109 362 270],'BackgroundColor','cyan');
pd = add_block([origen_pd '/Control articular por par'],[modelo '/PD y compensacion dinamica'], ...
    'Position',[440 109 584 261],'BackgroundColor','yellow');
detener = add_block('simulink/Sinks/Stop Simulation',[modelo '/Fin o proteccion'], ...
    'Position',[426 327 559 356]);
medidas = add_block('simulink/Signal Routing/Mux',[modelo '/Sensores articulares'], ...
    'Inputs','2','Position',[917 130 927 218]);
for k=1:3
    enlazar(modelo,interfaz,'Outport',k,pd,'Inport',k);
end
for k=1:2
    enlazar(modelo,planta,'Outport',k,pd,'Inport',3+k);
    enlazar(modelo,planta,'Outport',k,medidas,'Inport',k);
end
enlazar(modelo,medidas,'Outport',1,interfaz,'Inport',1);
enlazar(modelo,pd,'Outport',1,planta,'Inport',1);
enlazar(modelo,pd,'Outport',1,interfaz,'Inport',2);
enlazar(modelo,interfaz,'Outport',4,detener,'Inport',1);

etiquetas = ["q_r [rad]","qdot_r [rad/s]","tau_ff [N m]","fin"];
puertos = get_param(interfaz,'PortHandles');
for k=1:4
    set_param(get_param(puertos.Outport(k),'Line'),'Name',char(etiquetas(k)));
end
puertos = get_param(pd,'PortHandles');
set_param(get_param(puertos.Outport(1),'Line'),'Name','tau_motor [N m]');
puertos = get_param(medidas,'PortHandles');
set_param(get_param(puertos.Outport(1),'Line'),'Name','q, qdot medidos');

set_param(modelo,'Solver','ode15s','MaxStep','.005','RelTol','1e-6','AbsTol','1e-8', ...
    'StopTime',num2str(limite_t,17),'ReturnWorkspaceOutputs','on');
save_system(modelo,char(fullfile(carpeta,[modelo '.slx'])));
fprintf('Modelo articular nativo listo para el ensayo de %.3f s.\n',limite_t);
simulacion = sim(modelo);
datos = readtable(fullfile(carpeta,"trafico_brazo.csv"),'VariableNamingRule','preserve');
assert(height(datos)>0,'No se registraron intercambios de control.');
resumen = struct('version',version,'modelo',[modelo '.slx'],'periodo_s',periodo, ...
    'retraso_referencia_s',periodo,'masa_TCP_kg',2, ...
    'referencias_recibidas',height(datos),'ultimo_sello_s',datos.t_s(end), ...
    'tiempo_final_simulado_s',simulacion.tout(end), ...
    'terminado',logical(datos.terminado(end)),'proteccion',logical(datos.proteccion(end)), ...
    'muestras_pinza',sum(datos.pinza),'pares_maximos_Nm', ...
    max(abs(datos{:,compose("tau%d_Nm",1:6)}),[],1));
escribir_json(fullfile(carpeta,"resultado_brazo_integrado.json"),resumen);
try
    exportar_esquema_brazo(modelo,fullfile(carpeta,"esquema_brazo_integrado.png"));
catch ex
    warning('AETHER:EsquemaBrazo','No se exportó el esquema de Simulink: %s',ex.message);
end
disp(resumen)
end

function construir_planta(planta)
mando = add_block('simulink/Sources/In1',[planta '/Pares aplicados'], ...
    'Position',[20 95 56 120]);
repartir = add_block('simulink/Signal Routing/Demux',[planta '/Un par por junta'], ...
    'Outputs','6','Position',[95 64 104 350]);
enlazar(planta,mando,'Outport',1,repartir,'Inport',1);
nombres = {'Angulos','Velocidades'};
unidades = {'rad','rad/s'};
for k=1:2
    y=400+180*(k-1);
    paquetes(k)=add_block('simulink/Signal Routing/Mux',[planta '/' nombres{k} ' por junta'], ...
        'Inputs','6','Position',[1940 y 1950 y+120]); %#ok<AGROW>
    sensor=add_block('simulink/Sinks/Out1',[planta '/' nombres{k} ' medidos'], ...
        'Port',num2str(k),'Position',[2020 y+50 2060 y+72]);
    enlazar(planta,paquetes(k),'Outport',1,sensor,'Inport',1);
end
for k=1:6
    junta = sprintf('%s/j%d',planta,k);
    set_param(junta,'TorqueActuationMode','InputTorque','MotionActuationMode','ComputedMotion', ...
        'PositionTargetSpecify','on','PositionTargetValue',sprintf('q_inicial(%d)',k), ...
        'PositionTargetValueUnits','rad','VelocityTargetSpecify','on', ...
        'VelocityTargetValue',sprintf('v_inicial(%d)',k),'VelocityTargetValueUnits','rad/s', ...
        'SensePosition','on','SenseVelocity','on');
    pos = get_param(junta,'Position');
    x=pos(1); y=pos(2);
    par = add_block(['nesl_utility/Simulink-PS' newline 'Converter'], ...
        sprintf('%s/Convertir par J%d',planta,k),'Unit','N*m', ...
        'Position',[x-80 y+70 x-36 y+93]);
    enlazar(planta,repartir,'Outport',k,par,'Inport',1);
    enlazar(planta,par,'RConn',1,junta,'LConn',2);
    for j=1:2
        alto = y+105+37*(j-1);
        sensor=add_block(['nesl_utility/PS-Simulink' newline 'Converter'], ...
            sprintf('%s/%s J%d',planta,nombres{j},k),'Unit',unidades{j}, ...
            'Position',[x+38 alto x+76 alto+21]);
        enlazar(planta,junta,'RConn',j+1,sensor,'LConn',1);
        enlazar(planta,sensor,'Outport',1,paquetes(j),'Inport',k);
    end
end
end

function enlazar(sistema,a,ta,ia,b,tb,ib)
pa=get_param(a,'PortHandles');
pb=get_param(b,'PortHandles');
add_line(sistema,pa.(ta)(ia),pb.(tb)(ib),'autorouting','on');
end

function escribir_json(ruta,datos)
f=fopen(ruta,'wt');
assert(f>=0,'No se pudo guardar el resumen del banco.');
cerrar=onCleanup(@() fclose(f)); %#ok<NASGU>
fprintf(f,'%s\n',jsonencode(datos,PrettyPrint=true));
end

function cerrar_modelo(modelo)
if bdIsLoaded(modelo)
    close_system(modelo,0);
end
end
