function ejecutar_m13(out,limite)
% Construye, documenta y ejecuta el controlador discreto con ROS 2 nativo.
cfg = jsondecode(fileread(fullfile(out,'parametros.json')));
if nargin<2, limite = 225; end
assert(abs(cfg.periodo_control_s-.2)<1e-9)
ruta = [cfg.puntos(2:5,:); cfg.puntos(4:-1:1,:)];
paramControl = limite;
if isfield(cfg,'tolerancias_llegada_m')
    paramControl = [limite;cfg.tolerancias_llegada_m(:)];
end
mdl = 'aether_js6300_lazo_cerrado';
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl);
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','.2','StopTime',num2str(limite),'ReturnWorkspaceOutputs','on', ...
    'ScreenColor','white','ZoomFactor','100');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [mdl '/Recepción y publicación ROS 2'], 'FunctionName','intercambio_ros_m13', ...
    'Position',[45 132 201 229],'BackgroundColor','[0.81 0.90 0.96]');
algoritmo(mdl,'Percepción RGB', 'segmentar_m13.m',[291 267 411 331],'[0.83 0.92 0.87]');
algoritmo(mdl,'Supervisor y control', 'navegar_m13.m',[502 129 662 250],'[0.99 0.92 0.77]');
add_block('simulink/Sources/Constant',[mdl '/Ruta JS6300'],'Value',mat2str(ruta,15), ...
    'Position',[335 41 413 69]);
add_block('simulink/Sources/Constant',[mdl '/Horizonte y llegada'],'Value',mat2str(paramControl,15), ...
    'Position',[334 86 412 108]);
add_block('simulink/Discrete/Unit Delay',[mdl '/Confirmar envío'], ...
    'SampleTime','.2','Position',[727 216 795 251]);
add_block('simulink/Sinks/Stop Simulation',[mdl '/Fin de misión'], ...
    'Position',[847 213 924 251]);
add_block('simulink/Sinks/To Workspace',[mdl '/Registro'], ...
    'VariableName','consignas','SaveFormat','Array','Position',[746 122 849 154]);
add_line(mdl,'Recepción y publicación ROS 2/1','Supervisor y control/1','autorouting','on');
add_line(mdl,'Recepción y publicación ROS 2/2','Percepción RGB/1','autorouting','on');
add_line(mdl,'Percepción RGB/1','Supervisor y control/2','autorouting','on');
add_line(mdl,'Ruta JS6300/1','Supervisor y control/3','autorouting','on');
add_line(mdl,'Horizonte y llegada/1','Supervisor y control/4','autorouting','on');
add_line(mdl,'Supervisor y control/1','Registro/1','autorouting','on');
add_line(mdl,'Supervisor y control/1','Recepción y publicación ROS 2/1','autorouting','on');
add_line(mdl,'Supervisor y control/2','Confirmar envío/1','autorouting','on');
add_line(mdl,'Confirmar envío/1','Fin de misión/1');
Simulink.BlockDiagram.arrangeSystem(mdl,'FullLayout','true');
annotation = Simulink.Annotation(mdl,'AETHER   |   JS6300   |   Control discreto 5 Hz');
annotation.FontName = 'Times New Roman';
annotation.FontSize = 17;
annotation.Position = [26 19 410 49];
save_system(mdl,fullfile(out,[mdl '.slx']));
try
    print(['-s' mdl],'-dpng','-r200',fullfile(out,'modelo_simulink.png'));
catch ex
    warning('%s', ex.message);
end
result = sim(mdl);
consignas = reshape(result.consignas,8,[])';
consignas = unique(consignas,'rows','stable');
writematrix(consignas,fullfile(out,'consignas_simulink.csv'));
fprintf('Simulink completó %d pasos.\n',size(consignas,1));
close_system(mdl,0);
end

function algoritmo(mdl,nombre,archivo,pos,color)
path = [mdl '/' nombre];
add_block('simulink/User-Defined Functions/MATLAB Function',path, ...
    'Position',pos,'BackgroundColor',color);
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',path);
chart.Script = fileread(fullfile(fileparts(mfilename('fullpath')),archivo));
end
