function resultado = simular_r03(directorio, serie, modo)
%SIMULAR_R03 Dinámica inversa 6R usando bloques Simscape Multibody.
% Las propiedades se leen en SI. El casco se fija al marco mundial.
if nargin < 1
    raiz = fileparts(mfilename('fullpath'));
    while ~isfile(fullfile(raiz, 'environment.yml'))
        padre = fileparts(raiz);
        assert(~strcmp(raiz, padre), 'No se encontró la raíz del proyecto AETHER.');
        raiz = padre;
    end
    directorio = fullfile(raiz, 'build', 'detalle_actuadores');
end
if nargin < 2
    serie = 'R03';
end
if nargin < 3, modo = 'mesa'; end
if strcmp(modo,'impacto_urdf') || (strcmp(modo,'impacto') && strcmpi(serie,'R07'))
    resultado = dinamica_impacto_urdf(directorio,lower(char(serie)));
    return
end
if any(strcmp(modo,{'corte','impacto'}))
    resultado = dinamica_corte(directorio,lower(char(serie)),strcmp(modo,'impacto'));
    return
end
serie = lower(char(serie));
propiedades = 'propiedades_';
switch modo
    case 'orientacion'
        prefijo = 'orientacion_'; sufijo = '_orientacion';
    case 'prueba'
        propiedades = 'propiedades_prueba_';
        prefijo = 'trayectoria_prueba_'; sufijo = '_prueba';
    otherwise
        prefijo = 'trayectoria_'; sufijo = '';
end
datos = jsondecode(fileread(fullfile(directorio, [propiedades serie '.json'])));
trayectoria = readtable(fullfile(directorio, [prefijo serie '.csv']));
assert(endsWith(datos.revision, upper(serie)), 'La revisión del archivo físico no coincide.');
assert(numel(datos.juntas) == 6, 'Se requieren seis juntas revolutas en las propiedades.');
t = trayectoria.t_s;
q = trayectoria{:, compose("q%d_rad", 1:6)};
qd = trayectoria{:, compose("qd%d_rad_s", 1:6)};
tau = trayectoria{:, compose("tau%d_Nm", 1:6)};
tcp = trayectoria{:, {'tcp_x_m', 'tcp_y_m', 'tcp_z_m'}};
assert(numel(t) >= 3 && all(diff(t) > 0), 'El eje temporal debe ser estrictamente creciente.');
assert(all(isfinite([t, q, qd, tau, tcp]), 'all'), 'La trayectoria contiene valores no finitos.');

if strcmp(modo,'orientacion'), qdd = trayectoria{:, compose("qdd%d_rad_s2",1:6)};
else, qdd = derivar(qd,t); end
modelo = ['aether_6r_' serie sufijo];
if bdIsLoaded(modelo)
    close_system(modelo, 0);
end
load_system('simulink');
load_system('sm_lib');
load_system('nesl_utility');
new_system(modelo);
cerrar = onCleanup(@() close_system(modelo, 0)); %#ok<NASGU>

entorno = get_param(modelo, 'ModelWorkspace');
assignin(entorno, 'instantes_s', t);
set_param(modelo, 'StartTime', num2str(t(1), 17), 'StopTime', num2str(t(end), 17), ...
    'Solver', 'ode15s', 'RelTol', '1e-7', 'AbsTol', '1e-9', ...
    'MaxStep', num2str(min(diff(t)), 17), 'ReturnWorkspaceOutputs', 'on', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'instantes_s');

marcos = ['sm_lib/Frames and' newline 'Transforms/'];
utilidades = 'nesl_utility/';
mundo = add_block([marcos 'World Frame'], [modelo '/Base inmovil'], ...
    'Position', [45, 295, 90, 335]);
configuracion = add_block(['sm_lib/Utilities/Mechanism' newline 'Configuration'], ...
    [modelo '/Gravedad'], 'UniformGravity', 'Constant', 'GravityVector', '[0 0 -9.80665]', ...
    'Position', [45, 380, 90, 426]);
solver = add_block([utilidades 'Solver' newline 'Configuration'], [modelo '/Solver de Simscape'], ...
    'Position', [45, 475, 90, 526]);
origen = puerto(mundo, 'RConn', 1);
unir(modelo, origen, puerto(configuracion, 'RConn', 1));
unir(modelo, origen, puerto(solver, 'RConn', 1));
previo = origen;

for i = 1:6
    ajuste = datos.juntas(i);
    nombre = ['J' num2str(i)];
    x = 175 + 355*(i-1);
    eje = ajuste.eje(:).';
    assert(abs(norm(eje)-1) < 1e-12, 'El eje de %s no está normalizado.', nombre);
    [vector, giro] = rotacion_desde_z(eje);
    entrada = transformar(modelo, marcos, [nombre ' posicion y eje'], ...
        ajuste.desplazamiento_m, vector, giro, [x, 295, x+55, 335]);
    junta = add_block('sm_lib/Joints/Revolute Joint', [modelo '/' nombre ' ' ajuste.nombre], ...
        'TorqueActuationMode', 'ComputedTorque', 'MotionActuationMode', 'InputMotion', ...
        'SenseTorqueForce', 'on', 'Position', [x+105, 295, x+150, 335]);
    salida = transformar(modelo, marcos, [nombre ' marco del eslabon'], ...
        [0, 0, 0], vector, -giro, [x+225, 295, x+285, 335]);
    unir(modelo, previo, puerto(entrada, 'LConn', 1));
    unir(modelo, puerto(entrada, 'RConn', 1), puerto(junta, 'LConn', 1));
    unir(modelo, puerto(junta, 'RConn', 1), puerto(salida, 'LConn', 1));
    previo = puerto(salida, 'RConn', 1);

    cuerpo = inercia(modelo, [nombre ' inercia CAD'], datos.cuerpos.(ajuste.nombre), ...
        [x+235, 395, x+275, 435]);
    unir(modelo, previo, puerto(cuerpo, 'RConn', 1));

    converter = add_block([utilidades 'Simulink-PS' newline 'Converter'], ...
        [modelo '/' nombre ' posicion y derivadas SI'], 'Unit', 'rad', ...
        'FilteringAndDerivatives', 'provide', 'UdotUserProvided', '2', ...
        'Position', [x+102, 160, x+149, 198]);
    valores = [q(:,i), qd(:,i), qdd(:,i)];
    magnitudes = {'q', 'qd', 'qdd'};
    for j = 1:3
        variable = [magnitudes{j} num2str(i)];
        assignin(entorno, variable, [t, valores(:,j)]);
        y = 38+51*(j-1);
        fuente = add_block('simulink/Sources/From Workspace', ...
            [modelo '/' nombre ' ' magnitudes{j} ' referencia'], ...
            'VariableName', variable, 'SampleTime', '0', ...
            'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value', ...
            'Position', [x-12, y, x+51, y+28]);
        unir(modelo, puerto(fuente, 'Outport', 1), puerto(converter, 'Inport', j));
    end
    unir(modelo, puerto(converter, 'RConn', 1), puerto(junta, 'LConn', 2));
    registrar(modelo, utilidades, puerto(junta, 'RConn', 2), ...
        nombre, ['par' num2str(i)], 'N*m', [x+110, 475, x+150, 510]);
end

x = 2370;
herr = transformar(modelo, marcos, 'TCP y origen de carga', [datos.tcp_m, 0, 0], ...
    [1, 0, 0], 0, [x, 295, x+65, 335]);
unir(modelo, previo, puerto(herr, 'LConn', 1));
punta = puerto(herr, 'RConn', 1);
peso = inercia(modelo, 'Carga de referencia', datos.cuerpos.Carga, ...
    [x+30, 400, x+70, 440]);
unir(modelo, punta, puerto(peso, 'RConn', 1));
sensor = add_block([marcos 'Transform' newline 'Sensor'], [modelo '/Posicion del TCP'], ...
    'MeasurementFrame', 'World', 'SenseXYZ', 'on', 'Position', [x+130, 295, x+180, 335]);
unir(modelo, origen, puerto(sensor, 'LConn', 1));
unir(modelo, punta, puerto(sensor, 'RConn', 1));
registrar(modelo, utilidades, puerto(sensor, 'RConn', 2), ...
    'TCP', 'tcp_simscape', 'm', [x+180, 480, x+230, 515]);

archivo_modelo = fullfile(directorio, [modelo '.slx']);
save_system(modelo, archivo_modelo);
inicio = tic;
simulacion = sim(modelo);
tiempo_solver = toc(inicio);
par = zeros(size(tau));
for i = 1:6
    par(:,i) = obtener(simulacion.get(['par' num2str(i)]), t);
end
posicion = obtener(simulacion.get('tcp_simscape'), t);
desvio_par = max(abs(par-tau), [], 1);
desvio_tcp = max(vecnorm(posicion-tcp, 2, 2));

tabla = array2table([t, par, posicion], 'VariableNames', ...
    ["t_s", compose("tau%d_Nm", 1:6), "tcp_x_m", "tcp_y_m", "tcp_z_m"]);
writetable(tabla, fullfile(directorio, ['trayectoria_simscape_' serie sufijo '.csv']));
resultado = struct('revision', datos.revision, 'matlab', version, 'modelo', [modelo '.slx'], ...
    'juntas_revolutas', 6, 'muestras', numel(t), 'tiempo_simulacion_s', tiempo_solver, ...
    'picos_par_Nm', max(abs(par), [], 1), 'error_maximo_par_por_junta_Nm', desvio_par, ...
    'error_maximo_posicion_tcp_m', desvio_tcp, ...
    'tolerancia_par_Nm', 1e-4, 'tolerancia_tcp_m', 1e-7, ...
    'alcance', 'Dinámica inversa del manipulador 6R con base inmóvil, gravedad y carga CAD.');
ruta_dh = fullfile(directorio, ['tabla_dh_' serie '.json']);
if isfile(ruta_dh)
    resultado.dh = validar_dh(ruta_dh, q, tcp);
end
archivo = fopen(fullfile(directorio, ['resumen_simscape_' serie sufijo '.json']), 'w');
assert(archivo >= 0, 'No se pudo abrir el resumen de Simscape.');
cierre = onCleanup(@() fclose(archivo)); %#ok<NASGU>
fprintf(archivo, '%s\n', jsonencode(resultado, PrettyPrint=true));
disp(jsonencode(resultado, PrettyPrint=true));
assert(max(desvio_par) < resultado.tolerancia_par_Nm, 'El contraste de pares excede la tolerancia.');
assert(desvio_tcp < resultado.tolerancia_tcp_m, 'El contraste del TCP excede la tolerancia.');
end

function velocidad = derivar(valor, t)
% Derivada no uniforme de tres puntos, con extremos unilaterales de orden dos.
velocidad = zeros(size(valor));
for i = 1:numel(t)
    inicial = max(1, min(i-1, numel(t)-2));
    idx = inicial:inicial+2;
    x = (t(idx)-t(i)).';
    peso = [ones(1,3); x; x.^2] \ [0; 1; 0];
    velocidad(i,:) = peso.'*valor(idx,:);
end
end

function [axis, degrees] = rotacion_desde_z(eje)
axis = cross([0, 0, 1], eje);
norma = norm(axis);
degrees = atan2d(norma, eje(3));
if norma > 0
    axis = axis/norma;
else
    axis = [1, 0, 0];
end
end

function b = transformar(m, marcos, nombre, desplazamiento, axis, degrees, posicion)
b = add_block([marcos 'Rigid' newline 'Transform'], [m '/' nombre], ...
    'TranslationMethod', 'Cartesian', ...
    'TranslationCartesianOffset', mat2str(desplazamiento(:).', 17), ...
    'TranslationCartesianOffsetUnits', 'm', 'RotationMethod', 'ArbitraryAxis', ...
    'RotationArbitraryAxis', mat2str(axis, 17), ...
    'RotationAngle', num2str(degrees, 17), 'RotationAngleUnits', 'deg', ...
    'Position', posicion);
end

function b = inercia(m, nombre, datos, posicion)
I = datos.inercia;
assert(datasimetrico(I) && all(eig((I+I.')/2) > 0) && datos.masa > 0, ...
    'La matriz de inercia de %s no es admisible.', nombre);
b = add_block('sm_lib/Body Elements/Inertia', [m '/' nombre], ...
    'InertiaType', 'Custom', 'Mass', num2str(datos.masa, 17), 'MassUnits', 'kg', ...
    'CenterOfMass', mat2str(datos.com(:).', 17), 'CenterOfMassUnits', 'm', ...
    'MomentsOfInertia', mat2str(diag(I).', 17), 'MomentsOfInertiaUnits', 'kg*m^2', ...
    'ProductsOfInertia', mat2str([I(2,3), I(3,1), I(1,2)], 17), ...
    'ProductsOfInertiaUnits', 'kg*m^2', 'Position', posicion);
end

function ok = datasimetrico(I)
ok = isequal(size(I), [3 3]) && all(isfinite(I), 'all') && norm(I-I.', 'fro') < 1e-10;
end

function registrar(m, utilidades, entrada, nombre, variable, unidad, pos)
converter = add_block([utilidades 'PS-Simulink' newline 'Converter'], ...
    [m '/' nombre ' medida SI'], 'Unit', unidad, 'Position', pos);
destino = add_block('simulink/Sinks/To Workspace', [m '/' nombre ' registro'], ...
    'VariableName', variable, 'SaveFormat', 'Timeseries', ...
    'Position', pos+[65, 0, 100, 0]);
unir(m, entrada, puerto(converter, 'LConn', 1));
unir(m, puerto(converter, 'Outport', 1), puerto(destino, 'Inport', 1));
end

function h = puerto(b, tipo, i)
p = get_param(b, 'PortHandles');
assert(numel(p.(tipo)) >= i, 'Puerto %s(%d) ausente en %s.', tipo, i, getfullname(b));
h = p.(tipo)(i);
end

function unir(m, a, b)
add_line(m, a, b, 'autorouting', 'on');
end

function valor = obtener(registro, t)
[instantes, idx] = unique(registro.Time, 'last');
matriz = squeeze(registro.Data);
if ~iscolumn(matriz) && size(matriz, 1) ~= numel(registro.Time)
    matriz = matriz.';
end
valor = interp1(instantes, matriz(idx,:), t, 'linear');
assert(all(isfinite(valor), 'all'), 'El registro de Simscape no cubre los instantes de referencia.');
end

function r = validar_dh(archivo, q, tcp)
% Verifica la convención y una recuperación de pose completa con los seis ejes.
d = jsondecode(fileread(archivo));
estimado = zeros(size(tcp));
for j = 1:size(q,1)
    T = directa_dh(d,q(j,:));
    estimado(j,:) = T(1:3,4).';
end
muestra = deg2rad([17 79 -91 22 -54 31]).';
objetivo = directa_dh(d,muestra);
estimada = muestra + .04;
for k=1:20
    actual = directa_dh(d,estimada);
    delta = [objetivo(1:3,4)-actual(1:3,4); .35*reshape(objetivo(1:3,1:3)-actual(1:3,1:3),9,1)];
    if norm(delta)<1e-11, break; end
    J=zeros(12,6);
    for i=1:6
        paso=zeros(6,1); paso(i)=1e-6;
        A=directa_dh(d,estimada+paso); B=directa_dh(d,estimada-paso);
        J(:,i)=[A(1:3,4)-B(1:3,4);.35*reshape(A(1:3,1:3)-B(1:3,1:3),9,1)]/2e-6;
    end
    estimada=estimada+J\delta;
end
r = struct('muestras',size(q,1),'error_max_m',max(vecnorm(estimado-tcp,2,2)), ...
    'error_inversa_espacial_rad',norm(estimada-muestra,inf));
assert(r.error_max_m < 1e-8,'La tabla DH difiere de la trayectoria exportada.');
assert(r.error_inversa_espacial_rad < 1e-8,'Error de recuperación de la pose DH.');
end

function T = directa_dh(d,q)
T = d.base;
for i = 1:6
    a = d.a_m(i); b = d.d_m(i); angulo = q(i) + d.theta_offset_rad(i);
    c = cos(angulo); s = sin(angulo); ca = cos(d.alpha_rad(i)); sa = sin(d.alpha_rad(i));
    T = T * [c -s*ca s*sa a*c; s c*ca -c*sa a*s; 0 sa ca b; 0 0 0 1];
end
T = T*d.herramienta;
end

function resumen = dinamica_corte(directorio,serie,impacto)
% La planta evoluciona por gravedad y recibe exclusivamente fricción pasiva.
datos=jsondecode(fileread(fullfile(directorio,['propiedades_' serie '.json'])));
entrada=jsondecode(fileread(fullfile(directorio,['entradas_corte_' serie '.json'])));
assert(endsWith(datos.revision,upper(serie)) && strcmp(datos.revision,entrada.revision));
modelo=['aether_corte_' serie];
if impacto, modelo=['aether_impacto_' serie]; end
if bdIsLoaded(modelo), close_system(modelo,0); end
load_system('simulink'); load_system('sm_lib'); load_system('nesl_utility');
new_system(modelo);
cerrar=onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
marcos=['sm_lib/Frames and' newline 'Transforms/'];
utilidades='nesl_utility/';
set_param(modelo,'StopTime',num2str(entrada.horizonte_s,17),'Solver','ode15s', ...
    'RelTol','2e-6','AbsTol','2e-8','MaxStep','0.003','ReturnWorkspaceOutputs','on');
env=get_param(modelo,'ModelWorkspace');
assignin(env,'par',entrada.frenos.capacidad_min_Nm(:).');
assignin(env,'regularizacion',entrada.regularizacion_rad_s);
indicio=3;
if impacto, indicio=find(strcmp({entrada.configuracion.id},'corte_cerca_del_apoyo'),1); end
asignar_caso(env,entrada.configuracion(indicio),entrada);
world=add_block([marcos 'World Frame'],[modelo '/Base de corte'],'Position',[25 234 65 268]);
conf=add_block(['sm_lib/Utilities/Mechanism' newline 'Configuration'], ...
    [modelo '/Gravedad'], 'UniformGravity','Constant','GravityVector','gravedad', ...
    'Position',[25 329 70 368]);
solver=add_block([utilidades 'Solver' newline 'Configuration'],[modelo '/Solver'], ...
    'Position',[25 431 75 478]);
origen=puerto(world,'RConn',1);
unir(modelo,origen,puerto(conf,'RConn',1));
unir(modelo,origen,puerto(solver,'RConn',1));
previo=origen;
reloj=add_block('simulink/Sources/Clock',[modelo '/Tiempo desde el corte'], ...
    'Position',[26 85 74 110]);
for i=1:6
    ajuste=datos.juntas(i); id=['J' num2str(i)]; x=155+375*(i-1);
    [eje, giro]=rotacion_desde_z(ajuste.eje(:).');
    a=transformar(modelo,marcos,[id ' eje'],ajuste.desplazamiento_m,eje,giro,[x 235 x+48 270]);
    j=add_block('sm_lib/Joints/Revolute Joint',[modelo '/' id ' dinámica libre'], ...
        'TorqueActuationMode','InputTorque','MotionActuationMode','ComputedMotion', ...
        'PositionTargetSpecify','on','PositionTargetValue',sprintf('q0(%d)',i), ...
        'PositionTargetValueUnits','rad','VelocityTargetSpecify','on', ...
        'VelocityTargetValue',sprintf('v0(%d)',i),'VelocityTargetValueUnits','rad/s', ...
        'SensePosition','on','SenseVelocity','on','Position',[x+130 235 x+175 270]);
    b=transformar(modelo,marcos,[id ' eslabon'],[0 0 0],eje,-giro,[x+237 235 x+290 270]);
    unir(modelo,previo,puerto(a,'LConn',1));
    unir(modelo,puerto(a,'RConn',1),puerto(j,'LConn',1));
    unir(modelo,puerto(j,'RConn',1),puerto(b,'LConn',1));
    previo=puerto(b,'RConn',1);
    masa=inercia(modelo,[id ' inercia CAD'],datos.cuerpos.(ajuste.nombre),[x+245 368 x+292 411]);
    unir(modelo,previo,puerto(masa,'RConn',1));
    med=add_block([utilidades 'PS-Simulink' newline 'Converter'],[modelo '/' id ' velocidad SI'], ...
        'Unit','rad/s','Position',[x+186 114 x+221 139]);
    unir(modelo,puerto(j,'RConn',3),puerto(med,'LConn',1));
    rampa=add_block('simulink/User-Defined Functions/Fcn',[modelo '/' id ' retardo y rampa'], ...
        'Expr',sprintf('(u-retardo(%d))/rampa(%d)',i,i),'Position',[x 86 x+90 110]);
    sat=add_block('simulink/Discontinuities/Saturation',[modelo '/' id ' fuerza de muelles'], ...
        'UpperLimit','1','LowerLimit','0','Position',[x+100 86 x+142 110]);
    mux=add_block('simulink/Signal Routing/Mux',[modelo '/' id ' fase y velocidad'], ...
        'Inputs','2','Position',[x+245 81 x+257 147]);
    par=add_block('simulink/User-Defined Functions/Fcn',[modelo '/' id ' friccion pasiva'], ...
        'Expr',sprintf('-par(%d)*u(1)*tanh(u(2)/regularizacion)',i),'Position',[x+279 95 x+335 127]);
    ps=add_block([utilidades 'Simulink-PS' newline 'Converter'],[modelo '/' id ' par SI'], ...
        'Unit','N*m','Position',[x+132 166 x+173 188]);
    unir(modelo,puerto(reloj,'Outport',1),puerto(rampa,'Inport',1));
    unir(modelo,puerto(rampa,'Outport',1),puerto(sat,'Inport',1));
    unir(modelo,puerto(sat,'Outport',1),puerto(mux,'Inport',1));
    unir(modelo,puerto(med,'Outport',1),puerto(mux,'Inport',2));
    unir(modelo,puerto(mux,'Outport',1),puerto(par,'Inport',1));
    unir(modelo,puerto(par,'Outport',1),puerto(ps,'Inport',1));
    unir(modelo,puerto(ps,'RConn',1),puerto(j,'LConn',2));
    registrar(modelo,utilidades,puerto(j,'RConn',2),[id ' angulo'],sprintf('q%d',i),'rad', ...
        [x+167 470 x+207 497]);
end
herr=transformar(modelo,marcos,'TCP',[datos.tcp_m 0 0],[1 0 0],0,[2440 237 2493 270]);
unir(modelo,previo,puerto(herr,'LConn',1));
punta=puerto(herr,'RConn',1);
carga=inercia(modelo,'Portacarga de 2 kg',datos.cuerpos.Carga,[2520 275 2561 315]);
if impacto
    geometria=jsondecode(fileread(fullfile(directorio,['geometria_impacto_' serie '.json'])));
    seguro=jsondecode(fileread(fullfile(directorio,['seguro_pinza_' serie '.json'])));
    montar_impacto(modelo,marcos,utilidades,origen,previo,punta,puerto(carga,'RConn',1),geometria,env);
else
    unir(modelo,punta,puerto(carga,'RConn',1));
end
sens=add_block([marcos 'Transform' newline 'Sensor'],[modelo '/Medicion TCP'], ...
    'MeasurementFrame','World','SenseXYZ','on','Position',[2520 340 2570 393]);
unir(modelo,origen,puerto(sens,'LConn',1));
unir(modelo,punta,puerto(sens,'RConn',1));
registrar(modelo,utilidades,puerto(sens,'RConn',2),'TCP','tcp','m',[2600 337 2638 375]);
save_system(modelo,fullfile(directorio,[modelo '.slx']));
if impacto
    resumen=ensayar_impacto(modelo,directorio,serie,env,entrada,seguro,geometria,datos);
    return
end
resultados=struct('caso',{},'muestras',{},'error_TCP_mm',{},'error_articular_rad',{},'descenso_mm',{});
for i=[4 6 8]
    caso=entrada.configuracion(i);
    asignar_caso(env,caso,entrada);
    s=sim(modelo);
    ref=readtable(fullfile(directorio,['corte_' caso.id '_' serie '.csv']));
    t=ref.t_s;
    q=zeros(height(ref),6);
    for j=1:6, q(:,j)=obtener(s.get(sprintf('q%d',j)),t); end
    p=obtener(s.tcp,t);
    qref=ref{:,compose("q%d_rad",1:6)};
    pref=ref{:,{'tcp_x_m','tcp_y_m','tcp_z_m'}};
    error_mm=max(vecnorm(p-pref,2,2))*1000;
    resultados(end+1)=struct('caso',caso.id,'muestras',height(ref), ... %#ok<AGROW>
        'error_TCP_mm',error_mm,'error_articular_rad',max(abs(q-qref),[],'all'), ...
        'descenso_mm',1000*(p(1,3)-min(p(:,3))));
    writetable(array2table([t q p],'VariableNames', ...
        ["t_s",compose("q%d_rad",1:6),"tcp_x_m","tcp_y_m","tcp_z_m"]), ...
        fullfile(directorio,['simscape_corte_' caso.id '_' serie '.csv']));
    assert(error_mm<1.5,'Diferencia excesiva entre la planta libre y el cálculo independiente.');
end
resumen=struct('modelo',[modelo '.slx'],'version_matlab',version,'casos',resultados);
archivo=fopen(fullfile(directorio,['resumen_simscape_corte_' serie '.json']),'w');
assert(archivo>=0);
fprintf(archivo,'%s\n',jsonencode(resumen,PrettyPrint=true));
fclose(archivo);
disp(resumen);
end

function asignar_caso(env,c,entrada)
nombre='nominal';
if c.adverso, nombre='adverso'; end
assignin(env,'q0',c.q_rad(:).');
assignin(env,'v0',c.qd_rad_s(:).');
assignin(env,'gravedad',-c.gravedad_equivalente_m_s2(:).');
assignin(env,'retardo',entrada.frenos.retardo_s.(nombre)(:).');
assignin(env,'rampa',entrada.frenos.rampa_s.(nombre)(:).');
end

function montar_impacto(m,marcos,utilidades,mundo,brida,tcp,marcoCarga,g,env)
% Contacto unilateral de esquinas de envolventes CAD con la mesa finita.
% Una unión elástica de seis GDL representa la interfaz de las dos llaves.
mesa=g.mesas.recogida;
mitad=mesa.dimensiones_m(:).'/2;
superior=mesa.centro_m(:).'+[0 0 mitad(3)];
b=transformar(m,marcos,'Posicion mesa',superior,[1 0 0],0,[25 596 65 629]);
unir(m,mundo,puerto(b,'LConn',1));
tablero=add_block('sm_lib/Curves and Surfaces/Grid Surface',[m '/Tablero finito'], ...
    'XGridVector',mat2str([-mitad(1) mitad(1)],17),'YGridVector',mat2str([-mitad(2) mitad(2)],17), ...
    'ZHeights','zeros(2,2)','Position',[102 594 152 632]);
unir(m,puerto(b,'RConn',1),puerto(tablero,'LConn',1));

interfaz=g.interfaz;
k=interfaz.rigidez_translacion_N_m; c=interfaz.amortiguamiento_translacion_N_s_m;
kRot=interfaz.rigidez_giro_Nm_rad; cRot=interfaz.amortiguamiento_giro_Nms_rad;
sujecion=add_block('sm_lib/Joints/Bushing Joint',[m '/Llaves positivas elasticas del portacarga'], ...
    'SenseTotalForce','on','SenseTotalTorque','on','CompositeWrenchFrame','BaseFrame', ...
    'Position',[2530 569 2590 615]);
for i=1:3
    eje='xyz'; px=['P' eje(i)]; rx=['R' eje(i)];
    set_param(sujecion,[px 'SpringStiffness'],num2str(k(min(i,numel(k))),17), ...
        [px 'DampingCoefficient'],num2str(c(min(i,numel(c))),17), ...
        [rx 'SpringStiffness'],num2str(kRot(i),17),[rx 'SpringStiffnessUnits'],'N*m/rad', ...
        [rx 'DampingCoefficient'],num2str(cRot(i),17),[rx 'DampingCoefficientUnits'],'N*m/(rad/s)', ...
        [px 'PositionTargetSpecify'],'on',[px 'VelocityTargetSpecify'],'on', ...
        [rx 'PositionTargetSpecify'],'on',[rx 'VelocityTargetSpecify'],'on', ...
        [px 'SensePosition'],'on',[rx 'SensePosition'],'on');
end
unir(m,tcp,puerto(sujecion,'LConn',1));
portacarga=puerto(sujecion,'RConn',1);
unir(m,portacarga,marcoCarga);
for i=1:3
    registrar(m,utilidades,puerto(sujecion,'RConn',i+1),['Traslacion ' num2str(i)], ...
        ['du' num2str(i)],'m',[2780 450+39*i 2825 474+39*i]);
    registrar(m,utilidades,puerto(sujecion,'RConn',i+4),['Rotacion ' num2str(i)], ...
        ['dr' num2str(i)],'rad',[2980 450+39*i 3025 474+39*i]);
end
registrar(m,utilidades,puerto(sujecion,'RConn',8),'Fuerza de retencion','llavesF','N',[3180 500 3225 524]);
registrar(m,utilidades,puerto(sujecion,'RConn',9),'Par de retencion','llavesM','N*m',[3180 556 3225 580]);
if isfield(g,'asiento')
    montar_asiento(m,marcos,utilidades,tcp,portacarga,g.asiento);
end

assignin(env,'rigidezMesa',2.5e5); assignin(env,'amortiguamientoMesa',150);
nombres={'izquierda','derecha','portacarga'};
for i=1:3
    nombre=nombres{i}; f=g.contactos.(nombre); y=730+145*i;
    variable=['puntosContacto' num2str(i)];
    assignin(env,variable,puntos_superficie(f,2));
    nube=add_block('sm_lib/Curves and Surfaces/Point Cloud',[m '/Esquinas ' nombre], ...
        'CoordinatesMatrix',variable,'GraphicSphereRadius','0.0015', ...
        'Position',[315 y 370 y+39]);
    origen=brida;
    if strcmp(f.marco,'Carga'), origen=portacarga; end
    unir(m,origen,puerto(nube,'LConn',1));
    choque=add_block(['sm_lib/Forces and' newline 'Torques/Spatial Contact Force'], ...
        [m '/Contacto mesa ' nombre],'NormalStiffness','rigidezMesa', ...
        'NormalDamping','amortiguamientoMesa','NormalTransitionRegionWidth','0.0002', ...
        'CoefficientOfStaticFriction','0.35','CoefficientOfDynamicFriction','0.25', ...
        'SensePenetrationDepth','on','SenseNormalForceMagnitude','on', ...
        'ZeroCrossDetectContactStartAndEnd','on','Position',[465 y 540 y+47]);
    unir(m,puerto(tablero,'RConn',1),puerto(choque,'LConn',1));
    unir(m,puerto(nube,'RConn',1),puerto(choque,'RConn',1));
    registrar(m,utilidades,puerto(choque,'RConn',2),['Penetracion ' nombre], ...
        ['pcontacto' num2str(i)],'m',[645 y 693 y+25]);
    registrar(m,utilidades,puerto(choque,'RConn',3),['Normal ' nombre], ...
        ['ncontacto' num2str(i)],'N',[645 y+51 693 y+76]);
end
set_param(m,'Solver','ode15s','RelTol','8e-7','AbsTol','1e-9','MaxStep','0.00035');
end

function montar_asiento(m,marcos,utilidades,tcp,carga,asiento)
% El eje X local se dirige de la brida hacia el portacarga. La superficie
% solo transmite compresión cuando el portacarga consume la holgura axial.
marco=transformar(m,marcos,'Plano de reaccion de la brida',asiento.centro_plano_m, ...
    [0 1 0],90,[2530 1240 2580 1278]);
unir(m,tcp,puerto(marco,'LConn',1));
hx=asiento.semilados_z_y_m(1); hy=asiento.semilados_z_y_m(2);
plano=add_block('sm_lib/Curves and Surfaces/Grid Surface',[m '/Asiento unilateral'], ...
    'XGridVector',mat2str([-hx hx],17),'YGridVector',mat2str([-hy hy],17), ...
    'ZHeights','zeros(2,2)','Position',[2610 1240 2675 1278]);
unir(m,puerto(marco,'RConn',1),puerto(plano,'LConn',1));
nube=add_block('sm_lib/Curves and Surfaces/Point Cloud',[m '/Apoyos de la cara superior'], ...
    'CoordinatesMatrix',mat2str(asiento.puntos_carga_m,17), ...
    'GraphicSphereRadius','0.001','Position',[2610 1330 2675 1368]);
unir(m,carga,puerto(nube,'LConn',1));
contacto=add_block(['sm_lib/Forces and' newline 'Torques/Spatial Contact Force'], ...
    [m '/Compresion fuera de guias y husillo'], ...
    'NormalStiffness',num2str(asiento.rigidez_por_punto_N_m,17), ...
    'NormalDamping',num2str(asiento.amortiguamiento_por_punto_N_s_m,17), ...
    'NormalTransitionRegionWidth','0.00003', ...
    'CoefficientOfStaticFriction','0.20','CoefficientOfDynamicFriction','0.15', ...
    'SensePenetrationDepth','on','SenseNormalForceMagnitude','on', ...
    'ZeroCrossDetectContactStartAndEnd','on','Position',[2760 1260 2850 1320]);
unir(m,puerto(plano,'RConn',1),puerto(contacto,'LConn',1));
unir(m,puerto(nube,'RConn',1),puerto(contacto,'RConn',1));
registrar(m,utilidades,puerto(contacto,'RConn',2),'Compresion asiento','asientoP','m',[2920 1255 2970 1280]);
registrar(m,utilidades,puerto(contacto,'RConn',3),'Reaccion asiento','asientoN','N',[2920 1315 2970 1340]);
end

function puntos=puntos_superficie(caja,muestras)
[x1,x2,x3]=ndgrid(linspace(-1,1,muestras));
unitarios=[x1(:),x2(:),x3(:)];
superficie=unitarios(any(abs(unitarios)==1,2),:);
puntos=superficie.*caja.dimensiones_m(:).'/2+caja.centro_m(:).';
end

function resultado=ensayar_impacto(modelo,directorio,serie,env,entrada,seguro,g,datos)
interfaz=g.interfaz;
casos={
    'corte_durante_descenso','referencia_sin_impacto',2.5e5,150,0.00035,2;
    'corte_cerca_del_apoyo','mesa_nominal',2.5e5,150,0.00035,2;
    'sensibilidad_cierre_lento','mesa_nominal',2.5e5,150,0.00035,2;
    'sensibilidad_cierre_lento','mesa_complaciente',6.25e4,75,0.00035,2;
    'sensibilidad_cierre_lento','mesa_rigida',1e6,300,0.00035,2;
    'sensibilidad_cierre_lento','paso_fino',2.5e5,150,0.000175,2;
    'sensibilidad_cierre_lento','malla_fina',2.5e5*4/9,150*4/9,0.00035,3};
resumen=cell(1,size(casos,1));
for i=1:size(casos,1)
    id=casos{i,1}; escenario=casos{i,2};
    argumentos=entrada.configuracion(strcmp({entrada.configuracion.id},id));
    assert(isscalar(argumentos),'Falta el caso %s.',id);
    asignar_caso(env,argumentos,entrada);
    assignin(env,'rigidezMesa',casos{i,3});
    assignin(env,'amortiguamientoMesa',casos{i,4});
    set_param(modelo,'MaxStep',num2str(casos{i,5},17));
    nombresCuerpo={'izquierda','derecha','portacarga'};
    for j=1:3
        assignin(env,['puntosContacto' num2str(j)],puntos_superficie(g.contactos.(nombresCuerpo{j}),casos{i,6}));
    end
    s=sim(modelo);
    t=s.llavesF.Time(:);
    F=obtener(s.llavesF,t); M=obtener(s.llavesM,t);
    tcp=obtener(s.tcp,t);
    du=zeros(numel(t),3); dr=du; normal=du; profundidad=du;
    normalesPunto=cell(1,3);
    for j=1:3
        du(:,j)=obtener(s.get(['du' num2str(j)]),t);
        dr(:,j)=obtener(s.get(['dr' num2str(j)]),t);
        normalesPunto{j}=obtener(s.get(['ncontacto' num2str(j)]),t);
        normal(:,j)=sum(normalesPunto{j},2);
        profundidad(:,j)=max(obtener(s.get(['pcontacto' num2str(j)]),t),[],2);
    end
    equivalente=vecnorm(F,2,2)+vecnorm(M,2,2)/interfaz.brazo_par_minimo_m;
    % Envolvente de la apertura por la deformación de la unión y el juego del pestillo.
    apertura=abs(du(:,2))*1000+abs(dr(:,1))*interfaz.espesor_diente_z_mm/2 ...
        +abs(dr(:,3))*interfaz.espesor_diente_x_mm/2 ...
        +.5*seguro.apertura_por_juego_enclavado_mm;
    solape=interfaz.solape_inicial_mm-apertura;
    parHusillo=(abs(F(:,2))+vecnorm(M(:,[1 3]),2,2)/interfaz.brazo_par_minimo_m) ...
        *seguro.par_retroceso_sin_friccion_Nm/150;
    utilizacion=equivalente/interfaz.fuerza_admisible_N;
    pico_modos=struct();
    utilizacion_en_solape_limite=NaN;
    utilizacion_en_solape_2p5=NaN;
    riesgoFluencia=max(equivalente)>interfaz.umbral_fluencia_o_engrane_N;
    if isfield(interfaz,'verificacion_direccional')
        [utilizacion,modos,nombres_modo]=verificar_retencion_r07(F,M,interfaz,solape);
        piso_solape=interfaz.solape_minimo_exigido_mm;
        utilizacion_en_solape_limite=max(verificar_retencion_r07(F,M,interfaz,piso_solape));
        utilizacion_en_solape_2p5=max(verificar_retencion_r07(F,M,interfaz));
        pico_modos=cell2struct(num2cell(max(modos,[],1)),nombres_modo(:).',2);
        riesgoFluencia=max(utilizacion)>interfaz.verificacion_direccional.factor_fluencia;
    end
    pasa=max(utilizacion)<=1 ...
        && (isnan(utilizacion_en_solape_limite) || utilizacion_en_solape_limite<=1) ...
        && min(solape)>=interfaz.solape_minimo_exigido_mm ...
        && max(parHusillo)<=seguro.par_comprobacion_Nm/3;
    asientoN=zeros(numel(t),1); asientoP=asientoN; utilizaAsiento=0; picoPuntoAsiento=0;
    if isfield(g,'asiento')
        fuerzasAsiento=obtener(s.asientoN,t);
        asientoN=sum(fuerzasAsiento,2);
        picoPuntoAsiento=max(fuerzasAsiento,[],'all');
        asientoP=max(obtener(s.asientoP,t),[],2);
        utilizaAsiento=max(asientoN)/g.asiento.fuerza_admisible_N;
        if isfield(g.asiento,'fuerza_admisible_por_punto_N')
            utilizaAsiento=max(utilizaAsiento,picoPuntoAsiento/g.asiento.fuerza_admisible_por_punto_N);
        end
        pasa=pasa && utilizaAsiento<=1 && max(asientoP)<=g.asiento.carrera_elastica_max_m;
        riesgoFluencia=riesgoFluencia || max(asientoN)>g.asiento.umbral_fluencia_N;
    end
    primero=localizar_contacto(t,normal,normalesPunto,s,tcp,du,dr,g,datos,casos{i,6});
    reaccion_j6_F=zeros(numel(t),3); reaccion_j6_M=reaccion_j6_F;
    medidas_articulares=[];
    nombres_articulares=strings(1,0);
    maximos=struct();
    if isfield(interfaz,'verificacion_direccional')
        reaccion_j6_F=obtener(s.reaccionJ6F,t);
        reaccion_j6_M=obtener(s.reaccionJ6M,t);
        q=zeros(numel(t),6); qd=q; qdd=q;
        magnitudF=q; magnitudM=q;
        for j=1:6
            q(:,j)=obtener(s.get(sprintf('q%d',j)),t);
            qd(:,j)=obtener(s.get(sprintf('qd%d',j)),t);
            qdd(:,j)=obtener(s.get(sprintf('qdd%d',j)),t);
            fi=obtener(s.get(sprintf('reaccionJ%dF',j)),t);
            mi=obtener(s.get(sprintf('reaccionJ%dM',j)),t);
            magnitudF(:,j)=vecnorm(fi,2,2);
            magnitudM(:,j)=vecnorm(mi,2,2);
            if j<6
                medidas_articulares=[medidas_articulares fi mi]; %#ok<AGROW>
                nombres_articulares=[nombres_articulares, "J"+j+"_F"+["x","y","z"]+"_N", ...
                    "J"+j+"_M"+["x","y","z"]+"_Nm"]; %#ok<AGROW>
            end
        end
        [picoF,idxF]=max(magnitudF,[],1);
        [picoM,idxM]=max(magnitudM,[],1);
        maximos=struct('fuerza_N',picoF,'momento_Nm',picoM,'t_fuerza_s',t(idxF).', ...
            't_momento_s',t(idxM).','q_pico_fuerza_rad',q(idxF,:), ...
            'q_pico_momento_rad',q(idxM,:));
        medidas_articulares=[medidas_articulares q qd qdd modos];
        nombres_articulares=[nombres_articulares, "q"+(1:6)+"_rad", ...
            "qd"+(1:6)+"_rad_s", "qdd"+(1:6)+"_rad_s2", "U_"+string(nombres_modo)];
        assert(max(abs(q(1,:)-argumentos.q_rad(:).'))<1e-7, ...
            'Las posiciones iniciales de las juntas difieren del caso prescrito.');
    end
    resumen{i}=struct('caso',id,'escenario',escenario,'muestras',numel(t),'paso_maximo_s',casos{i,5}, ...
        'puntos_por_envolvente',size(normalesPunto{1},2), ...
        'rigidez_por_punto_N_m',casos{i,3},'amortiguamiento_por_punto_N_s_m',casos{i,4}, ...
        'hubo_contacto',~isempty(primero),'primer_contacto_mayor_1N',primero, ...
        'pico_normal_mesa_N',max(sum(normal,2)), ...
        'pico_normal_mesa_por_cuerpo_N',max(normal,[],1), ...
        'penetracion_numerica_mm',max(profundidad,[],'all')*1000, ...
        'pico_fuerza_llaves_N',max(vecnorm(F,2,2)),'pico_momento_llaves_Nm',max(vecnorm(M,2,2)), ...
        'pico_equivalente_llave_N',max(equivalente),'pico_par_husillo_Nm',max(parHusillo), ...
        'pico_utilizacion_retencion',max(utilizacion),'pico_utilizacion_por_modo',pico_modos, ...
        'pico_utilizacion_con_solape_limite',utilizacion_en_solape_limite, ...
        'pico_utilizacion_con_solape_2p5_mm',utilizacion_en_solape_2p5, ...
        'pico_fuerza_total_j6_N',max(vecnorm(reaccion_j6_F,2,2)), ...
        'pico_momento_total_j6_Nm',max(vecnorm(reaccion_j6_M,2,2)), ...
        'demanda_flexion_guia_elastica_MPa',interfaz.guia_flexion_MPa_por_N*max(equivalente), ...
        'pico_asiento_N',max(asientoN),'pico_punto_asiento_N',picoPuntoAsiento, ...
        'compresion_asiento_mm',1000*max(asientoP), ...
        'utilizacion_asiento',utilizaAsiento, ...
        'solape_minimo_mm',min(solape),'perdida_geometrica_prevista',any(solape<=0), ...
        'supera_umbral_fluencia_o_engrane',riesgoFluencia,'cumple_criterio_retencion',pasa);
    if isfield(interfaz,'verificacion_direccional')
        resumen{i}.maximos_articulares=maximos;
    end
    nombres=["t_s", "Fx_N", "Fy_N", "Fz_N", "Mx_Nm", "My_Nm", "Mz_Nm", ...
        "dx_m", "dy_m", "dz_m", "rx_rad", "ry_rad", "rz_rad", ...
        "normal_mesa_I_N", "normal_mesa_D_N", "normal_mesa_carga_N", ...
        "penetracion_I_m", "penetracion_D_m", "penetracion_carga_m", ...
        "tcp_x_m", "tcp_y_m", "tcp_z_m", "equivalente_llave_N", "solape_mm", "par_husillo_Nm", ...
        "asiento_N", "asiento_compresion_m", "utilizacion_retencion", ...
        "J6_Fx_N", "J6_Fy_N", "J6_Fz_N", "J6_Mx_Nm", "J6_My_Nm", "J6_Mz_Nm"];
    tabla=array2table([t,F,M,du,dr,normal,profundidad,tcp,equivalente,solape,parHusillo,asientoN,asientoP, ...
        utilizacion,reaccion_j6_F,reaccion_j6_M,medidas_articulares], ...
        'VariableNames',[nombres nombres_articulares]);
    writetable(tabla,fullfile(directorio,['impacto_' id '_' escenario '_' serie '.csv']));
    fprintf('%s %s: N=%.1f, envolvente eq.=%.1f N, U=%.3f, solape %.3f mm, pasa=%d\n', ...
        id,escenario,resumen{i}.pico_normal_mesa_N,max(equivalente),max(utilizacion),min(solape),pasa);
end
normal=[resumen{3}.pico_normal_mesa_N,resumen{6}.pico_normal_mesa_N];
equivalente=[resumen{3}.pico_equivalente_llave_N,resumen{6}.pico_equivalente_llave_N];
util=[resumen{3}.pico_utilizacion_retencion,resumen{6}.pico_utilizacion_retencion];
variacion=struct('normal_mesa_rel',abs(normal(1)/normal(2)-1), ...
    'fuerza_equivalente_rel',abs(equivalente(1)/equivalente(2)-1), ...
    'utilizacion_retencion_rel',abs(util(1)/util(2)-1));
resultado=struct('modelo',[modelo '.slx'],'version_matlab',version,'interfaz',interfaz, ...
    'sha256_CAD',g.sha256_CAD,'casos',[resumen{:}], ...
    'comprobacion_paso_mitad',variacion, ...
    'cotejo_malla','Nube de 8 y 26 puntos. Rigidez y amortiguamiento ajustados para conservar su suma por cara.', ...
    'alcance',['Impacto con tablero finito y casco anclado. Unión elástica equivalente, ' ...
    'sin plasticidad ni desprendimiento automático. El resultado se coteja por fuerza y solape.']);
if isfield(g,'asiento'), resultado.asiento=g.asiento; end
f=fopen(fullfile(directorio,['resumen_simscape_impacto_' serie '.json']),'w');
assert(f>=0); fprintf(f,'%s\n',jsonencode(resultado,PrettyPrint=true)); fclose(f);
end

function resultado=localizar_contacto(t,normal,normalesPunto,s,tcp,du,dr,g,datos,muestras)
% Ubica el punto con mayor reacción en el primer instante con suma > 1 N.
fila=find(sum(normal,2)>1,1);
resultado=[];
if isempty(fila), return; end
[~,cuerpo]=max(normal(fila,:));
[~,punto]=max(normalesPunto{cuerpo}(fila,:));
nombres={'izquierda','derecha','portacarga'};
nombre=nombres{cuerpo}; envolvente=g.contactos.(nombre);
puntos=puntos_superficie(envolvente,muestras);
x=puntos(punto,:).';
R=eye(3);
for j=1:6
    angulos=obtener(s.get(['q' num2str(j)]),t);
    R=R*rotacion_eje(datos.juntas(j).eje,angulos(fila));
end
if strcmp(envolvente.marco,'Carga')
    x=du(fila,:).'+rotacion_eje([1 0 0],dr(fila,1))*rotacion_eje([0 1 0],dr(fila,2)) ...
        *rotacion_eje([0 0 1],dr(fila,3))*x;
else
    x=x-[datos.tcp_m;0;0];
end
resultado=struct('instante_ms',1000*t(fila),'cuerpo',nombre, ...
    'punto_mm_en_base',1000*(tcp(fila,:).'+R*x));
end

function R=rotacion_eje(eje,q)
x=eje(1); y=eje(2); z=eje(3);
S=[0 -z y;z 0 -x;-y x 0];
R=eye(3)+sin(q)*S+(1-cos(q))*S^2;
end

function resumen=dinamica_impacto_urdf(directorio,serie)
% Conserva los eslabones e inercias importados por smimport. Sustituye la
% soldadura de la carga por contacto y retención medible.
[ok,ruta]=fileattrib(directorio);
assert(ok && ruta.directory,'Falta el directorio de la revisión.');
directorio=ruta.Name;
datos=jsondecode(fileread(fullfile(directorio,['propiedades_' serie '.json'])));
entrada=jsondecode(fileread(fullfile(directorio,['entradas_corte_' serie '.json'])));
geometria=jsondecode(fileread(fullfile(directorio,['geometria_impacto_' serie '.json'])));
seguro=jsondecode(fileread(fullfile(directorio,['seguro_pinza_' serie '.json'])));
carpeta=fullfile(directorio,'urdf');
actual=pwd;
cd(carpeta);
volver=onCleanup(@() cd(actual)); %#ok<NASGU>
archivo=['aether_' serie '.urdf'];
manifiesto=jsondecode(fileread(['urdf_parametros_' serie '.json']));
assert(strcmp(manifiesto.sha256_cad,geometria.sha256_CAD) && ...
    strcmp(manifiesto.revision,entrada.revision) && strcmp(manifiesto.revision,datos.revision), ...
    'El URDF, las condiciones de corte y los contactos pertenecen a revisiones distintas.');
robot=importrobot(archivo,'DataFormat','row','MeshPath',carpeta);
eslabones=[robot.Bodies{:}];
assert(abs(sum([eslabones.Mass])-manifiesto.masa_kg)<1e-8);
longitud=getTransform(robot,homeConfiguration(robot),'tool0','brida');
assert(norm(longitud(1:3,4)-[datos.tcp_m;0;0])<1e-8);
modelo=['aether_impacto_urdf_' serie];
if bdIsLoaded(modelo), close_system(modelo,0); end
load_system('simulink'); load_system('sm_lib'); load_system('nesl_utility');
smimport(archivo,'ModelName',modelo);
cerrar=onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
marcos=['sm_lib/Frames and' newline 'Transforms/']; utilidades='nesl_utility/';
entorno=get_param(modelo,'ModelWorkspace');
assignin(entorno,'par',entrada.frenos.capacidad_min_Nm(:).');
assignin(entorno,'regularizacion',entrada.regularizacion_rad_s);
inicio=entrada.configuracion(strcmp({entrada.configuracion.id},'sensibilidad_cierre_lento'));
asignar_caso(entorno,inicio,entrada);
set_param([modelo '/MechanismConfiguration'],'UniformGravity','Constant','GravityVector','gravedad');
set_param(modelo,'StopTime',num2str(entrada.horizonte_s,17),'ReturnWorkspaceOutputs','on');
reloj=add_block('simulink/Sources/Clock',[modelo '/Tiempo desde el corte'], ...
    'Position',[30 310 70 340]);

for i=1:6
    nombre=['j' num2str(i)];
    j=[modelo '/' nombre];
    set_param(j,'TorqueActuationMode','InputTorque','MotionActuationMode','ComputedMotion', ...
        'PositionTargetSpecify','on','PositionTargetValue',sprintf('q0(%d)',i), ...
        'PositionTargetValueUnits','rad','VelocityTargetSpecify','on', ...
        'VelocityTargetValue',sprintf('v0(%d)',i),'VelocityTargetValueUnits','rad/s', ...
        'SensePosition','on','SenseVelocity','on');
    con_reacciones=isfield(geometria.interfaz,'verificacion_direccional');
    bloques_freno(modelo,utilidades,reloj,j,i,con_reacciones);
    if con_reacciones
        set_param(j,'SenseAcceleration','on','SenseTotalForce','on','SenseTotalTorque','on', ...
            'CompositeWrenchDir','FollowerOnBase','CompositeWrenchFrame','FollowerFrame');
        x=150+380*(i-1);
        registrar(modelo,utilidades,puerto(j,'RConn',4),sprintf('Aceleracion J%d',i), ...
            sprintf('qdd%d',i),'rad/s^2',[x+90 495 x+145 525]);
        registrar(modelo,utilidades,puerto(j,'RConn',5),sprintf('Fuerza total J%d',i), ...
            sprintf('reaccionJ%dF',i),'N',[x+90 535 x+145 565]);
        registrar(modelo,utilidades,puerto(j,'RConn',6),sprintf('Momento total J%d',i), ...
            sprintf('reaccionJ%dM',i),'N*m',[x+90 595 x+145 625]);
    end
end

delete_block([modelo '/acople_carga']);
tcp=puerto([modelo '/tool0'],'RConn',1);
carga=puerto([modelo '/portacarga'],'LConn',1);
mundo=puerto([modelo '/World'],'RConn',1);
b=transformar(modelo,marcos,'Marco geometrico de brida',-longitud(1:3,4), ...
    [1 0 0],0,[2340 542 2396 589]);
unir(modelo,tcp,puerto(b,'LConn',1));
montar_impacto(modelo,marcos,utilidades,mundo,puerto(b,'RConn',1),tcp,carga,geometria,entorno);
s=add_block([marcos 'Transform' newline 'Sensor'],[modelo '/Medicion TCP'], ...
    'MeasurementFrame','World','SenseXYZ','on','Position',[2498 385 2545 431]);
unir(modelo,mundo,puerto(s,'LConn',1));
unir(modelo,tcp,puerto(s,'RConn',1));
registrar(modelo,utilidades,puerto(s,'RConn',2),'TCP','tcp','m',[2600 385 2655 435]);
destino=fullfile(carpeta,[modelo '.slx']);
save_system(modelo,destino);
resumen=ensayar_impacto(modelo,directorio,serie,entorno,entrada,seguro,geometria,datos);
resumen.urdf=fullfile('urdf',archivo);
resumen.modelo=fullfile('urdf',[modelo '.slx']);
resumen.masa_importada_kg=sum([eslabones.Mass]);
resumen.planta='smimport, eslabones y juntas del URDF; soldadura de carga sustituida por contacto.';
if isfield(manifiesto,'sha256_urdf'), resumen.sha256_urdf=manifiesto.sha256_urdf; end
for i=1:numel(resumen.casos)
    c=resumen.casos(i);
    inicial=entrada.configuracion(strcmp({entrada.configuracion.id},c.caso));
    T=getTransform(robot,inicial.q_rad(:).','tool0','base_link');
    ruta=['impacto_' c.caso '_' c.escenario '_' serie '.csv'];
    traza=readtable(fullfile(directorio,ruta));
    resumen.casos(i).error_TCP_inicial_m=norm(traza{1,{'tcp_x_m','tcp_y_m','tcp_z_m'}}-T(1:3,4).');
end
assert(max([resumen.casos.error_TCP_inicial_m])<1e-7, ...
    'La posición inicial de Simscape difiere del TCP del URDF.');
f=fopen(fullfile(directorio,['resumen_simscape_impacto_' serie '.json']),'w');
assert(f>=0); fprintf(f,'%s\n',jsonencode(resumen,PrettyPrint=true)); fclose(f);
end

function bloques_freno(modelo,utilidades,reloj,j,i,medir_velocidad)
nombre=['j' num2str(i)];
x=150+380*(i-1);
med=add_block([utilidades 'PS-Simulink' newline 'Converter'],[modelo '/' nombre ' velocidad SI'], ...
    'Unit','rad/s','Position',[x+100 385 x+135 414]);
unir(modelo,puerto(j,'RConn',3),puerto(med,'LConn',1));
rampa=add_block('simulink/User-Defined Functions/Fcn',[modelo '/' nombre ' retardo y rampa'], ...
    'Expr',sprintf('(u-retardo(%d))/rampa(%d)',i,i),'Position',[x 267 x+100 293]);
sat=add_block('simulink/Discontinuities/Saturation',[modelo '/' nombre ' aplicación'], ...
    'UpperLimit','1','LowerLimit','0','Position',[x+110 267 x+150 293]);
mux=add_block('simulink/Signal Routing/Mux',[modelo '/' nombre ' fuerza y ángulo'], ...
    'Inputs','2','Position',[x+164 281 x+174 391]);
par=add_block('simulink/User-Defined Functions/Fcn',[modelo '/' nombre ' fricción pasiva'], ...
    'Expr',sprintf('-par(%d)*u(1)*tanh(u(2)/regularizacion)',i),'Position',[x+191 309 x+284 338]);
ps=add_block([utilidades 'Simulink-PS' newline 'Converter'],[modelo '/' nombre ' par SI'], ...
    'Unit','N*m','Position',[x+295 309 x+339 337]);
unir(modelo,puerto(reloj,'Outport',1),puerto(rampa,'Inport',1));
unir(modelo,puerto(rampa,'Outport',1),puerto(sat,'Inport',1));
unir(modelo,puerto(sat,'Outport',1),puerto(mux,'Inport',1));
unir(modelo,puerto(med,'Outport',1),puerto(mux,'Inport',2));
if medir_velocidad
    destino=add_block('simulink/Sinks/To Workspace',[modelo '/' nombre ' registro velocidad'], ...
        'VariableName',sprintf('qd%d',i),'SaveFormat','Timeseries', ...
        'Position',[x+180 415 x+250 445]);
    unir(modelo,puerto(med,'Outport',1),puerto(destino,'Inport',1));
end
unir(modelo,puerto(mux,'Outport',1),puerto(par,'Inport',1));
unir(modelo,puerto(par,'Outport',1),puerto(ps,'Inport',1));
unir(modelo,puerto(ps,'RConn',1),puerto(j,'LConn',2));
registrar(modelo,utilidades,puerto(j,'RConn',2),[nombre ' ángulo'],sprintf('q%d',i),'rad', ...
    [x+90 458 x+145 489]);
end
