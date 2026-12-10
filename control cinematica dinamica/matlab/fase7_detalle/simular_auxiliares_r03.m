function resultado = simular_auxiliares_r03(directorio, serie)
% Bloques de dimensionamiento de las dos orugas y del motorreductor de pinza.
if nargin < 2, serie = 'r03'; end
serie = lower(char(serie));
d = jsondecode(fileread(fullfile(directorio,['simulacion_' serie '.json'])));
p = readtable(fullfile(directorio,'cierre_pinza.csv'));
g = jsondecode(fileread(fullfile(directorio,['propiedades_' serie '.json'])));
pinza = jsondecode(fileread(fullfile(directorio,'dimensionamiento_pinza.json')));
nombre = ['aether_auxiliares_' serie];
if bdIsLoaded(nombre), close_system(nombre,0); end
new_system(nombre);
cierre = onCleanup(@() close_system(nombre,0)); %#ok<NASGU>
entorno = get_param(nombre,'ModelWorkspace');
t = p.tiempo_s;
radio = g.ejes_oruga.radio_m;
via = g.ejes_oruga.via_m;
contacto = g.ejes_oruga.entre_centros_m;
c = pinza.parametros_cierre;
duracion = pinza.cierre_y_precarga(1);
u = min(t/duracion,1);
acel = c.carrera_mordaza_m*60*u.*(1-u).*(1-2*u)/duracion^2;
dato = [t, p.normal_por_mordaza_N, acel, repmat(d.traccion.coef_lateral_max,size(t))];
assignin(entorno,'condiciones',dato);
assignin(entorno,'m',d.masa_kg);
assignin(entorno,'r',radio);
assignin(entorno,'via',via);
assignin(entorno,'contacto',contacto);
assignin(entorno,'a',d.traccion.aceleracion_recta_m_s2);
assignin(entorno,'crr',d.traccion.coef_rodadura_adverso);
assignin(entorno,'paso',c.paso_husillo_m);
assignin(entorno,'relacion',c.relacion_correa);
assignin(entorno,'etaCorrea',c.eficiencia_correa);
assignin(entorno,'etaHusillo',pinza.cierre(1).eficiencia_husillo_asumida);
assignin(entorno,'resistencia',c.resistencia_guia_N);
assignin(entorno,'inercia',c.inercia_reducida_kg_m2);
set_param(nombre,'StopTime',num2str(t(end),17),'Solver','FixedStepDiscrete', ...
    'FixedStep',num2str(t(2)-t(1),17),'ReturnWorkspaceOutputs','on');
add_block('simulink/Sources/From Workspace',[nombre '/Normal, inercia y friccion'], ...
    'VariableName','condiciones','Position',[40 135 180 165]);
funciones = {
    'Recta','m*r*(a+9.80665*crr)/2';
    'Giro','r*(u(3)*m*9.80665*contacto/(4*via)+m*9.80665*crr/2)';
    'Pinza',['2*(u(1)+resistencia)*paso/(2*pi*etaHusillo*relacion*etaCorrea)' ...
             '+inercia*abs(u(2))*2*pi/paso*relacion']};
for i=1:3
    id=funciones{i,1}; y=58+70*i;
    add_block('simulink/User-Defined Functions/Fcn',[nombre '/' id], ...
        'Expr',funciones{i,2}, 'Position',[250 y 390 y+29]);
    add_block('simulink/Sinks/To Workspace',[nombre '/Par ' id], ...
        'VariableName',['par' id], 'SaveFormat','Timeseries','Position',[465 y 548 y+29]);
    add_line(nombre,'Normal, inercia y friccion/1',[id '/1'],'autorouting','on');
    add_line(nombre,[id '/1'],['Par ' id '/1'],'autorouting','on');
end
save_system(nombre,fullfile(directorio,[nombre '.slx']));
r=sim(nombre);
x=r.parRecta; y=r.parGiro; z=r.parPinza;
resultado=struct('revision',d.revision,'modelo',[nombre '.slx'], ...
    'par_recta_por_oruga_Nm',max(x.Data),'par_giro_por_oruga_Nm',max(y.Data), ...
    'par_pico_pinza_Nm',max(z.Data),'muestras',numel(z.Time));
assert(abs(resultado.par_recta_por_oruga_Nm-d.traccion.par_por_oruga_Nm)<1e-9);
assert(abs(resultado.par_giro_por_oruga_Nm-max(cell2mat(struct2cell(d.traccion.par_giro_por_oruga_Nm))))<1e-9);
assert(abs(resultado.par_pico_pinza_Nm-pinza.cierre(1).max_par_gearmotor_Nm)<1e-8);
destino=fopen(fullfile(directorio,['resumen_auxiliares_' serie '.json']),'w');
terminar=onCleanup(@() fclose(destino)); %#ok<NASGU>
fprintf(destino,'%s\n',jsonencode(resultado,PrettyPrint=true));
disp(resultado);
end
