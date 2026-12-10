function resultado = animar_urdf_r06(directorio, serie)
% Añade una referencia de estiba a preparación al diagrama importado.
% Las seis entradas pueden sustituirse por señales de un controlador.
if nargin<2, serie='R06'; end
sufijo=lower(char(serie));
anterior=pwd;
cd(directorio);
volver=onCleanup(@() cd(anterior)); %#ok<NASGU>
id=['aether_urdf_' sufijo];
load_system([id '.slx']);
movimiento=['aether_urdf_animacion_' sufijo];
if bdIsLoaded(movimiento), close_system(movimiento,0); end
save_system(id,[movimiento '.slx']);
if bdIsLoaded(id), close_system(id,0); end
load_system([movimiento '.slx']);
param=jsondecode(fileread(['urdf_parametros_' sufijo '.json']));
q0=param.estiba_rad(:).';
datos=jsondecode(fileread(['../estiba_' sufijo '.json']));
destino=deg2rad(datos.preparacion_deg(:).');
tiempo=6;
if isfield(param,'velocidad_articular_rad_s')
    tiempo=max(tiempo,1.875*max(abs(destino-q0))/param.velocidad_articular_rad_s);
end
t=linspace(0,tiempo,181).';
u=t/tiempo;
q=q0+(10*u.^3-15*u.^4+6*u.^5).*(destino-q0);
v=(30*u.^2-60*u.^3+30*u.^4).*(destino-q0)/tiempo;
a=(60*u-180*u.^2+120*u.^3).*(destino-q0)/tiempo^2;
entorno=get_param(movimiento,'ModelWorkspace');
load_system('nesl_utility');
lista=find_system(movimiento,'LookUnderMasks','all','FollowLinks','on','Type','Block');
for i=1:6
    nombre=sprintf('j%d',i);
    candidatos=lista(cellfun(@(b) strcmp(get_param(b,'Name'),nombre),lista));
    assert(numel(candidatos)==1,'Falta la junta %s',nombre);
    b=candidatos{1};
    set_param(b,'PositionTargetSpecify','off','TorqueActuationMode','ComputedTorque', ...
        'MotionActuationMode','InputMotion','SensePosition','on');
    padre=get_param(b,'Parent');
    box=get_param(b,'Position');
    origen=box(1)-270;
    alto=box(2)+125;
    converter=add_block(['nesl_utility/Simulink-PS' newline 'Converter'], ...
        [padre '/' nombre ' referencia SI'],'Unit','rad', ...
        'FilteringAndDerivatives','provide','UdotUserProvided','2', ...
        'Position',[origen+130 alto origen+195 alto+68]);
    entradas=get_param(converter,'PortHandles');
    valores=[q(:,i) v(:,i) a(:,i)];
    for k=1:3
        variable=sprintf('referencia_j%d_%d',i,k);
        assignin(entorno,variable,[t valores(:,k)]);
        fila=alto+36*(k-1);
        fuente=add_block('simulink/Sources/From Workspace',[padre '/' variable], ...
            'VariableName',variable,'SampleTime','0','Interpolate','on', ...
            'OutputAfterFinalValue','Holding final value', ...
            'Position',[origen fila origen+105 fila+22]);
        puerto=get_param(fuente,'PortHandles');
        add_line(padre,puerto.Outport(1),entradas.Inport(k),'autorouting','on');
    end
    extremo=get_param(b,'PortHandles');
    add_line(padre,entradas.RConn(1),extremo.LConn(2),'autorouting','on');
    lectura=add_block(['nesl_utility/PS-Simulink' newline 'Converter'],[padre '/' nombre ' medida SI'], ...
        'Unit','rad','Position',[box(3)+45 alto box(3)+100 alto+30]);
    puertos=get_param(lectura,'PortHandles');
    add_line(padre,extremo.RConn(2),puertos.LConn(1),'autorouting','on');
    registro=add_block('simulink/Sinks/To Workspace',[padre '/' nombre ' posicion'], ...
        'SaveFormat','Timeseries','VariableName',[nombre '_rad'], ...
        'Position',[box(3)+125 alto box(3)+212 alto+30]);
    salida=get_param(registro,'PortHandles');
    add_line(padre,puertos.Outport(1),salida.Inport(1),'autorouting','on');
end
set_param(movimiento,'StopTime',num2str(tiempo),'Solver','ode15s','MaxStep','0.025', ...
    'ReturnWorkspaceOutputs','on');
s=sim(movimiento);
final=zeros(1,6);
for i=1:6
    valor=s.get(sprintf('j%d_rad',i));
    final(i)=valor.Data(end);
end
errorFinal=max(abs(final-destino));
assert(errorFinal<1e-5,'La animación difiere de la postura de preparación.');
save_system(movimiento,[movimiento '.slx']);
resultado=struct('modelo',[movimiento '.slx'],'duracion_s',tiempo, ...
    'posicion_final_rad',final,'error_final_rad',errorFinal, ...
    'velocidad_maxima_rad_s',max(abs(v),[],'all'));
f=fopen(['verificacion_animacion_' sufijo '.json'],'w');
assert(f>=0);
fprintf(f,'%s\n',jsonencode(resultado,PrettyPrint=true));
fclose(f);
end
