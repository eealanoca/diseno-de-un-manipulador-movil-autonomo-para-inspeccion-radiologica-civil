function ejecutar_actuacion_m20(carpeta, periodo)
% Ejecuta la compuerta de actuación del lazo ROS 2 y Gazebo en Simulink.
arguments
    carpeta (1,1) string
    periodo (1,1) double {mustBeFinite,mustBePositive} = 0.2
end

if ~isfolder(carpeta), mkdir(carpeta); end
enlace = ["solicitud.csv", "respuesta.csv", "listo.txt", "actuacion_simulink.csv"];
assert(~any(isfile(fullfile(carpeta,enlace))), ...
    'El intercambio M20 requiere un directorio sin mensajes de otra ejecución.');
mdl = 'aether_actuacion_ros_m20';
new_system(mdl);
cierre = onCleanup(@() close_system(mdl,0));
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','periodo_control','StopTime','inf','ScreenColor','white');
ws = get_param(mdl,'ModelWorkspace');
assignin(ws,'periodo_control',periodo);
assignin(ws,'carpeta_intercambio',carpeta);

bloque(mdl,'User-Defined Functions/Level-2 MATLAB S-Function','Intercambio ROS 2', ...
    [32 106 173 252],'[0.87 0.94 0.99]','FunctionName','intercambio_actuacion_m20', ...
    'Parameters','carpeta_intercambio,periodo_control');
bloque(mdl,'Math Operations/MinMax','Límite superior', ...
    [289 111 353 162],'[0.98 0.94 0.86]','Function','min','Inputs','2');
bloque(mdl,'Math Operations/Gain','Límite inferior', ...
    [266 187 312 232],'[0.98 0.94 0.86]','Gain','-1','ShowName','off');
bloque(mdl,'Math Operations/MinMax','Saturación por eje', ...
    [433 137 503 188],'[0.98 0.94 0.86]','Function','max','Inputs','2');
bloque(mdl,'Logic and Bit Operations/Logical Operator','Misión activa', ...
    [289 319 347 355],'[0.94 0.94 0.94]','Operator','NOT');
bloque(mdl,'Logic and Bit Operations/Logical Operator','Permiso efectivo', ...
    [433 294 503 338],'[0.94 0.94 0.94]','Operator','AND','Inputs','2');
bloque(mdl,'Sources/Constant','Paro', ...
    [433 225 503 253],'[0.94 0.94 0.94]','Value','[0;0]');
bloque(mdl,'Signal Routing/Switch','Consigna aplicada', ...
    [587 132 661 208],'[0.88 0.95 0.89]', ...
    'Criteria','u2 >= Threshold','Threshold','0.5');
bloque(mdl,'Discrete/Unit Delay','Confirmar último envío', ...
    [433 372 503 415],'[0.94 0.94 0.94]','SampleTime','periodo_control');
bloque(mdl,'Sinks/Stop Simulation','Fin de la prueba', ...
    [587 372 661 415],'[0.88 0.95 0.89]');

lineas = {
    'Intercambio ROS 2/1','Límite superior/1'
    'Intercambio ROS 2/2','Límite superior/2'
    'Intercambio ROS 2/2','Límite inferior/1'
    'Límite superior/1','Saturación por eje/1'
    'Intercambio ROS 2/3','Permiso efectivo/1'
    'Intercambio ROS 2/4','Misión activa/1'
    'Misión activa/1','Permiso efectivo/2'
    'Saturación por eje/1','Consigna aplicada/1'
    'Permiso efectivo/1','Consigna aplicada/2'
    'Paro/1','Consigna aplicada/3'
    'Consigna aplicada/1','Intercambio ROS 2/1'
    'Intercambio ROS 2/4','Confirmar último envío/1'
    'Confirmar último envío/1','Fin de la prueba/1'};
for i=1:size(lineas,1)
    add_line(mdl,lineas{i,1},lineas{i,2},'autorouting','on');
end
origen = get_param([mdl '/Límite inferior'],'PortHandles');
destino = get_param([mdl '/Saturación por eje'],'PortHandles');
p = get_param(origen.Outport(1),'Position');
q = get_param(destino.Inport(2),'Position');
add_line(mdl,[p;393 p(2);393 q(2);q]);
titulo = Simulink.Annotation(mdl,'AETHER M20 · Compuerta discreta de actuación');
titulo.FontName = 'Times New Roman';
titulo.FontSize = 16;
titulo.Position = [32 38 420 59];
rotulo = Simulink.Annotation(mdl,'Límite inferior');
rotulo.FontName = 'Times New Roman';
rotulo.FontSize = 12;
rotulo.Position = [276 236 352 254];
save_system(mdl,fullfile(carpeta,mdl + ".slx"));
sim(mdl);
print(['-s' mdl],'-dpng','-r180',fullfile(carpeta,'esquema_actuacion_m20.png'));
end

function bloque(mdl,biblioteca,nombre,posicion,color,varargin)
add_block(['simulink/' biblioteca],[mdl '/' nombre], ...
    'Position',posicion,'BackgroundColor',color, ...
    'FontName','Times New Roman','FontSize','12',varargin{:});
end
