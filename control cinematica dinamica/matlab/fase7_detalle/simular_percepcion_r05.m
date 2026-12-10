function resultado = simular_percepcion_r05(directorio, serie)
% Comprobación de permisos y cota de parada con datos de navegación vigentes.
if nargin<2, serie='R05'; end
sufijo=lower(char(serie));
p=jsondecode(fileread(fullfile(directorio,['navegacion_' sufijo '.json'])));
modelo=['aether_percepcion_' sufijo];
if bdIsLoaded(modelo), close_system(modelo,0); end
new_system(modelo);
cerrar=onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
env=get_param(modelo,'ModelWorkspace');
% Alimentación, brazo recogido, frenos, pestillo, LiDAR válido,
% cámara válida, base detenida, carga apoyada, orden de abrir,
% velocidad, estabilizadores recogidos, estabilizadores desplegados y bloqueados,
% y distancia libre estimada por la percepción frontal.
v=p.velocidad_frontal_propuesta_m_s;
d=p.distancia_util_asumida_m;
pruebas=[1 1 1 1 1 1 0 0 0 v 1 0 d;
         0 1 1 1 1 1 0 0 0 v 1 0 d;
         1 1 1 1 0 1 0 0 0 v 1 0 d;
         1 1 1 1 1 0 0 0 0 v 1 0 d;
         1 0 0 1 1 1 0 0 1 0 0 1 d;
         1 0 0 1 1 1 1 0 1 0 0 1 d;
         1 0 1 1 1 1 1 1 1 0 0 1 d;
         0 0 1 1 0 0 1 1 1 0 0 1 d;
         1 1 1 1 1 1 1 0 0 v 0 1 d;
         1 0 1 1 1 1 1 1 1 0 0 0 d;
         1 1 1 1 1 1 0 0 0 v 1 0 d/2];
assignin(env,'pruebas',[(0:size(pruebas,1)-1).' pruebas]);
assignin(env,'latencia',p.respuesta_s);
assignin(env,'frenado',p.frenado_m_s2);
assignin(env,'reserva',p.reserva_frontal_m);
set_param(modelo,'StopTime',num2str(size(pruebas,1)-1), ...
    'Solver','FixedStepDiscrete','FixedStep','1','ReturnWorkspaceOutputs','on');
add_block('simulink/Sources/From Workspace',[modelo '/Casos de maniobra'], ...
    'VariableName','pruebas','Position',[45 110 160 150]);
expr={'u(1)*u(2)*u(3)*u(4)*u(5)*u(6)*u(11)*(1-u(12))', ...
      'u(1)*u(7)*u(8)*u(9)*u(12)', ...
      'u(1)*u(4)*u(7)*u(12)', ...
      'reserva+u(10)*latencia+u(10)^2/(2*frenado)', 'u(13)'};
ids={'condiciones_marcha','liberacion','maniobra_cargada','distancia','distancia_libre'};
for i=1:numel(ids)
    id=ids{i}; y=42+70*i;
    add_block('simulink/User-Defined Functions/Fcn',[modelo '/' id], ...
        'Expr',expr{i},'Position',[250 y 382 y+28]);
    add_block('simulink/Sinks/To Workspace',[modelo '/Registro ' id], ...
        'VariableName',id,'SaveFormat','Timeseries','Position',[440 y 525 y+28]);
    add_line(modelo,'Casos de maniobra/1',[id '/1'],'autorouting','on');
    add_line(modelo,[id '/1'],['Registro ' id '/1'],'autorouting','on');
end
add_block('simulink/Logic and Bit Operations/Relational Operator',[modelo '/Distancia suficiente'], ...
    'Operator','>=','Position',[570 320 615 359]);
add_block('simulink/Logic and Bit Operations/Logical Operator',[modelo '/Permiso de marcha'], ...
    'Operator','AND','Inputs','2','Position',[660 112 700 154]);
add_block('simulink/Sinks/To Workspace',[modelo '/Registro marcha'], ...
    'VariableName','marcha','SaveFormat','Timeseries','Position',[755 118 850 145]);
add_line(modelo,'distancia_libre/1','Distancia suficiente/1','autorouting','on');
add_line(modelo,'distancia/1','Distancia suficiente/2','autorouting','on');
add_line(modelo,'condiciones_marcha/1','Permiso de marcha/1','autorouting','on');
add_line(modelo,'Distancia suficiente/1','Permiso de marcha/2','autorouting','on');
add_line(modelo,'Permiso de marcha/1','Registro marcha/1','autorouting','on');
save_system(modelo,fullfile(directorio,[modelo '.slx']));
s=sim(modelo);
marcha=double(s.marcha.Data(:)); liberacion=s.liberacion.Data(:);
assert(isequal(marcha,[1 0 0 0 0 0 0 0 0 0 0]'));
assert(isequal(liberacion,[0 0 0 0 0 0 1 0 0 0 0]'));
assert(isequal(s.maniobra_cargada.Data(:),[0 0 0 0 0 1 1 0 1 0 0]'));
assert(abs(max(s.distancia.Data)-p.distancia_requerida_m)<1e-12);
resultado=struct('modelo',[modelo '.slx'],'casos',length(marcha), ...
    'marcha_habilitada',marcha,'liberacion_habilitada',liberacion, ...
    'maniobra_cargada_habilitada',s.maniobra_cargada.Data(:), ...
    'distancia_frontal_requerida_m',max(s.distancia.Data), ...
    'distancia_frontal_caso_insuficiente_m',s.distancia_libre.Data(end));
fid=fopen(fullfile(directorio,['resumen_percepcion_' sufijo '.json']),'w'); assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(resultado,PrettyPrint=true)); fclose(fid);
disp(resultado);
end
