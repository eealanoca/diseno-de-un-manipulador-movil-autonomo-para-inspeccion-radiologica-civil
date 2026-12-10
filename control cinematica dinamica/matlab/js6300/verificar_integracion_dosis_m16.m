function resumen = verificar_integracion_dosis_m16(registro, carpeta, revision)
% Contrasta en Simulink la integral de la tasa aplicada al supervisor de ROS 2.
arguments
    registro (1,1) string
    carpeta (1,1) string
    revision (1,1) string {mustBeMember(revision, ["m16", "m17", "m18"])} = "m16"
end

canales = ["dosimetro", "computadora", "convertidor", "lidar", "camara", ...
    "supervisor", "logica_5V", "adaptador_can", "driver_pinza"];
tabla = readtable(registro, VariableNamingRule="preserve");
tROS = tabla.t_s;
conPresupuesto = revision ~= "m16";
prefijoTasa = "tasa_cota_";
if conPresupuesto
    % El registro instrumentado ya incorpora el arbitraje entre la sonda y el mapa.
    prefijoTasa = "tasa_";
end
tasa = tabla{:, prefijoTasa + canales + "_Gy_s"};
referencia = tabla{:, "cota_" + canales + "_Gy"};
cfg = jsondecode(fileread(fullfile(fileparts(registro), "parametros.json")));
paso = cfg.periodo_control_s;
toleranciaTiempo = 1e-10;
assert(numel(tROS) >= 2 && all(isfinite(tROS)) && tROS(1) >= 0 ...
    && all(abs(diff(tROS)-paso) < toleranciaTiempo), ...
    'La traza debe conservar el muestreo del supervisor sin huecos.');
assert(all(isfinite(tasa) & tasa >= 0, 'all') && all(isfinite(referencia), 'all'), ...
    'El cotejo requiere una traza válida de tasas y dosis de control.');

dosisInicial = zeros(1, numel(canales));
if isfield(cfg.dosis, 'dosis_previa_Gy')
    historial = cfg.dosis.dosis_previa_Gy;
    for j = 1:numel(canales)
        if isfield(historial, canales(j))
            dosisInicial(j) = historial.(canales(j));
        end
    end
end
assert(all(isfinite(dosisInicial) & dosisInicial >= 0), ...
    'La dosis previa debe ser finita y no negativa.');
% La primera orden ROS ocurre después de la inicialización de Gazebo.
% El primer intervalo integra desde t=0, mientras los demás duran 0,20 s.
tiempoModelo = (0:numel(tROS)-1).' * paso;
intervalo = [tROS(1); diff(tROS)];

mdl = char("aether_integracion_dosis_" + revision);
new_system(mdl, 'Model');
cierre = onCleanup(@() close_system(mdl, 0));
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'periodo_s', 'StartTime', '0', 'StopTime', 'fin_s', ...
    'SaveOutput', 'on', 'OutputSaveName', 'dosis_bloques', ...
    'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on');
ws = get_param(mdl, 'ModelWorkspace');
assignin(ws, 'periodo_s', paso);
assignin(ws, 'fin_s', tiempoModelo(end));
assignin(ws, 'tasa_ros_Gy_s', [tiempoModelo tasa]);
assignin(ws, 'intervalo_ros_s', [tiempoModelo intervalo]);
assignin(ws, 'tasa_inicial_Gy_s', tasa(1,:));
assignin(ws, 'dosis_previa_Gy', dosisInicial);

bloque(mdl, 'Sources/From Workspace', 'Cota de tasa ROS', [35 84 150 128], ...
    '[0.88 0.94 0.99]', 'VariableName', 'tasa_ros_Gy_s', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
    'SampleTime', 'periodo_s');
bloque(mdl, 'Discrete/Unit Delay', 'Tasa previa', [202 176 270 218], ...
    '[0.93 0.93 0.93]', 'InitialCondition', 'tasa_inicial_Gy_s', ...
    'SampleTime', 'periodo_s');
bloque(mdl, 'Math Operations/MinMax', 'Máximo por canal', [338 80 402 142], ...
    '[0.98 0.94 0.86]', 'Inputs', '2', 'Function', 'max');
bloque(mdl, 'Sources/From Workspace', 'Intervalo ROS', [430 176 528 218], ...
    '[0.88 0.94 0.99]', 'VariableName', 'intervalo_ros_s', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
    'SampleTime', 'periodo_s');
bloque(mdl, 'Math Operations/Product', 'Dosis incremental', [562 83 616 144], ...
    '[0.98 0.94 0.86]', 'Inputs', '**');
bloque(mdl, 'Math Operations/Sum', 'Acumulación', [680 83 733 144], ...
    '[0.98 0.94 0.86]', 'Inputs', '++', 'ShowName', 'off');
bloque(mdl, 'Discrete/Unit Delay', 'Dosis previa', [680 176 733 218], ...
    '[0.93 0.93 0.93]', 'Orientation', 'left', ...
    'InitialCondition', 'dosis_previa_Gy', 'SampleTime', 'periodo_s');
bloque(mdl, 'Sinks/Out1', 'Dosis acumulada', [851 105 884 123], ...
    '[0.88 0.95 0.89]');

conexiones = {
    'Cota de tasa ROS/1', 'Máximo por canal/1'
    'Cota de tasa ROS/1', 'Tasa previa/1'
    'Tasa previa/1', 'Máximo por canal/2'
    'Máximo por canal/1', 'Dosis incremental/1'
    'Intervalo ROS/1', 'Dosis incremental/2'
    'Dosis incremental/1', 'Acumulación/1'
    'Dosis previa/1', 'Acumulación/2'
    'Acumulación/1', 'Dosis acumulada/1'
    'Acumulación/1', 'Dosis previa/1'};
for i = 1:size(conexiones, 1)
    add_line(mdl, conexiones{i,1}, conexiones{i,2}, 'autorouting', 'on');
end
if conPresupuesto
    limites = cfg.dosis.presupuesto_Gy;
    presupuesto = repmat(limites.general, size(canales));
    for j = 1:numel(canales)
        if isfield(limites, canales(j))
            presupuesto(j) = limites.(canales(j));
        end
    end
    assert(all(isfinite(presupuesto) & presupuesto > 0), ...
        'Los presupuestos de dosis deben ser finitos y positivos.');
    assignin(ws, 'inverso_presupuesto_Gy', 1./presupuesto);
    bloque(mdl, 'Math Operations/Gain', 'Fracción de dosis', [800 170 870 214], ...
        '[0.98 0.94 0.86]', 'Gain', 'inverso_presupuesto_Gy');
    bloque(mdl, 'Sinks/Out1', 'Fracción del presupuesto', [961 180 994 198], ...
        '[0.88 0.95 0.89]');
    add_line(mdl, 'Acumulación/1', 'Fracción de dosis/1', 'autorouting', 'on');
    add_line(mdl, 'Fracción de dosis/1', 'Fracción del presupuesto/1', 'autorouting', 'on');
end
titulo = Simulink.Annotation(mdl, "AETHER " + upper(revision) + " · Integración de nueve canales");
titulo.Position = [34 20 395 39];
titulo.FontName = 'Times New Roman';
titulo.FontSize = 15;
unidades = Simulink.Annotation(mdl, 'Tasa en Gy(Si)/s · Intervalo en s · Dosis en Gy(Si)');
unidades.Position = [34 258 420 278];
unidades.FontName = 'Times New Roman';
unidades.FontSize = 12;

simulada = sim(mdl);
datos = valores_salida(simulada.dosis_bloques, 1, tiempoModelo, toleranciaTiempo);
assert(isequal(size(datos), size(referencia)), ...
    'El resultado de Simulink no conserva los nueve canales.');
errorAbsoluto = abs(datos - referencia);
maximos = max(errorAbsoluto, [], 1);
toleranciaGy = 1e-10;
assert(all(maximos <= toleranciaGy), ...
    'Diferencia máxima Simulink–ROS: %.6g Gy(Si).', max(maximos));

if ~isfolder(carpeta)
    mkdir(carpeta);
end
save_system(mdl, fullfile(carpeta, mdl + ".slx"));
print(['-s' mdl], '-dpng', '-r180', fullfile(carpeta, "esquema_simulink_" + revision + ".png"));
salida = array2table([tROS datos referencia errorAbsoluto], ...
    VariableNames=["t_s", "simulink_" + canales + "_Gy", ...
    "ros_" + canales + "_Gy", "error_" + canales + "_Gy"]);
resumen = struct( ...
    'registro_ros', registro, ...
    'matlab', version('-release'), ...
    'solucionador', 'FixedStepDiscrete', ...
    'periodo_s', paso, ...
    'primer_sello_ros_s', tROS(1), ...
    'ultimo_sello_ros_s', tROS(end), ...
    'muestras', numel(tROS), ...
    'canales', canales, ...
    'dosis_anterior_mision_Gy', dosisInicial, ...
    'final_simulink_Gy', datos(end,:), ...
    'final_ros_Gy', referencia(end,:), ...
    'error_maximo_por_canal_Gy', maximos, ...
    'error_maximo_Gy', max(maximos), ...
    'tolerancia_Gy', toleranciaGy);
if conPresupuesto
    fraccion = valores_salida(simulada.dosis_bloques, 2, tiempoModelo, toleranciaTiempo);
    assert(isequal(size(fraccion), size(referencia)), ...
        'La fracción de dosis debe conservar los nueve canales.');
    fraccionROS = referencia./presupuesto;
    errorFraccion = max(abs(fraccion-fraccionROS), [], "all");
    assert(errorFraccion <= toleranciaGy/min(presupuesto), ...
        'Diferencia máxima de fracción Simulink–ROS: %.6g.', errorFraccion);
    tablaFraccion = array2table([fraccion fraccionROS], ...
        VariableNames=["simulink_fraccion_" + canales, "ros_fraccion_" + canales]);
    salida = [salida tablaFraccion];
    resumen.presupuesto_Gy = presupuesto;
    resumen.fraccion_final = fraccion(end,:);
    resumen.error_maximo_fraccion = errorFraccion;
end
writetable(salida, fullfile(carpeta, "cotejo_simulink_" + revision + ".csv"));
fid = fopen(fullfile(carpeta, "verificacion_simulink_" + revision + ".json"), 'w', 'n', 'UTF-8');
assert(fid >= 0, 'No se pudo guardar el resumen del cotejo.');
cierreResumen = onCleanup(@() fclose(fid));
fprintf(fid, '%s\n', jsonencode(resumen, PrettyPrint=true));
fprintf('Cotejo Simulink–ROS: %d muestras, %d canales, error máximo %.3g Gy(Si).\n', ...
    numel(tROS), numel(canales), max(maximos));
end

function datos = valores_salida(registro, puerto, tiempo, tolerancia)
senal = registro.getElement(puerto).Values;
assert(numel(senal.Time) == numel(tiempo) && max(abs(senal.Time - tiempo)) < tolerancia, ...
    'Simulink registró %d de %d muestras con los sellos esperados.', ...
    numel(senal.Time), numel(tiempo));
datos = senal.Data;
if ~senal.IsTimeFirst
    datos = permute(datos, [ndims(datos), 1:ndims(datos)-1]);
end
datos = reshape(datos, numel(tiempo), []);
end

function bloque(modelo, biblioteca, nombre, posicion, color, varargin)
add_block(['simulink/' biblioteca], [modelo '/' nombre], ...
    'Position', posicion, 'BackgroundColor', color, ...
    'FontName', 'Times New Roman', 'FontSize', '12', varargin{:});
end
