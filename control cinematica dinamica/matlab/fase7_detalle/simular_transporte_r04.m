function resultado = simular_transporte_r04(directorio,serie)
% Balance en el plano de apoyo. El brazo permanece recogido con carga.
if nargin<2, serie='R04'; end
serie=lower(char(serie));
t = readtable(fullfile(directorio,['casos_transporte_' serie '.csv']));
p = jsondecode(fileread(fullfile(directorio,['transporte_' serie '.json'])));
d = jsondecode(fileread(fullfile(directorio,['propiedades_' serie '.json'])));
modelo = ['aether_transporte_' serie];
if bdIsLoaded(modelo), close_system(modelo,0); end
new_system(modelo);
cerrar = onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
env = get_param(modelo,'ModelWorkspace');
in = [(0:height(t)-1)' t{:,2:8}];
variables = struct('casos',in,'m',p.masa_estiba_kg,'g',9.80665, ...
    'cx',p.com_estiba_m(1),'cy',p.com_estiba_m(2),'cz',p.com_estiba_m(3), ...
    'izz',p.inercia_z_kg_m2,'crr',p.coef_rodadura,'muy',p.coef_lateral_giro, ...
    'l',d.ejes_oruga.entre_centros_m,'b',d.ejes_oruga.via_m, ...
    'r',d.ejes_oruga.radio_m,'eta',p.rendimiento);
campos = fieldnames(variables);
for i=1:numel(campos), assignin(env,campos{i},variables.(campos{i})); end
set_param(modelo,'StopTime',num2str(height(t)-1), ...
    'Solver','FixedStepDiscrete','FixedStep','1','ReturnWorkspaceOutputs','on');
add_block('simulink/Sources/From Workspace',[modelo '/Condiciones de transporte'], ...
    'VariableName','casos','Position',[30 132 170 162]);
primera = {
    'Normal','g*cos(u(1))*cos(u(2))';
    'Longitudinal','u(3)+g*sin(u(1))';
    'Transversal','u(4)+g*sin(u(2))*cos(u(1))';
    'Aceleracion de giro','u(5)';
    'Sentido de recta','u(6)';
    'Sentido de giro','u(7)'};
etapa(modelo,'Condiciones de transporte','Aceleraciones y modos',primera,250);
segunda = {
    'Fuerza longitudinal','m*(u(2)+crr*u(1)*u(5))';
    'Momento de guiñada','izz*u(4)+u(6)*(muy*m*u(1)*l/4+crr*m*u(1)*b/2)+m*(cx*u(3)-cy*u(2))';
    'Apoyo longitudinal','cx-cz*u(2)/u(1)';
    'Apoyo transversal','cy-cz*u(3)/u(1)'};
etapa(modelo,'Aceleraciones y modos','Esfuerzos y apoyo',segunda,605);
tercera = {
    'Par izquierdo','(u(1)/2-u(2)/b)*r/eta';
    'Par derecho','(u(1)/2+u(2)/b)*r/eta';
    'Apoyo X','u(3)';
    'Apoyo Y','u(4)'};
canales = {'parI','parD','apoyoX','apoyoY'};
for i=1:4
    y=25+64*i; id=tercera{i,1};
    funcion(modelo,'Esfuerzos y apoyo',id,tercera{i,2},950,y);
    add_block('simulink/Sinks/To Workspace',[modelo '/Registro ' canales{i}], ...
        'VariableName',canales{i},'SaveFormat','Timeseries','Position',[1160 y 1250 y+24]);
    add_line(modelo,[id '/1'],['Registro ' canales{i} '/1'],'autorouting','on');
end
save_system(modelo,fullfile(directorio,[modelo '.slx']));
out=sim(modelo);
valores=[out.parI.Data(:),out.parD.Data(:),out.apoyoX.Data(:),out.apoyoY.Data(:)];
ref=t{:,{'par_I_Nm','par_D_Nm','apoyo_x_m','apoyo_y_m'}};
assert(isequal(size(valores),size(ref)));
error_max=max(abs(valores-ref),[],'all');
assert(error_max<1e-10,'Los bloques discrepan del cálculo de transporte.');
permitidos=t.permitido==1;
par_pico=max(abs(valores(permitidos,1:2)),[],'all');
margen=min(p.semi_apoyo_m(:).'-abs(valores(permitidos,3:4)),[],'all')*1000;
resultado=struct('modelo',[modelo '.slx'],'muestras',height(t), ...
    'muestras_permitidas',nnz(permitidos), ...
    'par_pico_por_oruga_Nm',par_pico,'margen_minimo_mm',margen, ...
    'diferencia_maxima_por_canal',max(abs(valores-ref),[],1));
archivo=fopen(fullfile(directorio,['resumen_transporte_simulink_' serie '.json']),'w');
assert(archivo>=0);
cerrar_archivo=onCleanup(@() fclose(archivo)); %#ok<NASGU>
fprintf(archivo,'%s\n',jsonencode(resultado,PrettyPrint=true));
disp(resultado);
end

function etapa(modelo, origen, salida, expresiones, x)
cantidad=size(expresiones,1);
add_block('simulink/Signal Routing/Mux',[modelo '/' salida], ...
    'Inputs',num2str(cantidad),'Position',[x+200 55 x+225 73+60*cantidad]);
for i=1:cantidad
    id=expresiones{i,1}; y=25+64*i;
    funcion(modelo,origen,id,expresiones{i,2},x,y);
    add_line(modelo,[id '/1'],[salida '/' num2str(i)],'autorouting','on');
end
end

function funcion(modelo, origen, id, expr, x, y)
add_block('simulink/User-Defined Functions/Fcn',[modelo '/' id], ...
    'Expr',expr,'Position',[x y x+145 y+24]);
add_line(modelo,[origen '/1'],[id '/1'],'autorouting','on');
end
