function resultado = generar_alimentacion_r07()
% Circuitos físicos de precarga y de corriente de la bobina J2.
sistema = fileparts(fileparts(fileparts(mfilename('fullpath'))));
p = jsondecode(fileread(fullfile(sistema,'modelos','fase8','parametros_r07.json')));
ruta = fullfile(sistema,'estudios','fase8');
d = jsondecode(fileread(fullfile(ruta,'resumen_electromecanico.json')));
assert(strcmp(p.revision,d.revision));
V = p.alimentacion.bus_V;
R = p.pre_carga.resistencia_ohm;
C = p.pre_carga.capacidad_bus_F;
L = p.ensayo_bobina.inductancia_J2_H;
t_corte = p.ensayo_bobina.corte_s;
i_inf = d.frenos.J2.I_caliente_A;
Rcoil = V/i_inf;
modelo = 'aether_alimentacion_r07';
if bdIsLoaded(modelo), close_system(modelo,0); end
load_system('fl_lib'); load_system('nesl_utility'); load_system('simulink');
new_system(modelo);
cerrar = onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
base = 'fl_lib/Electrical/';
elem = [base 'Electrical Elements/'];
sensor = [base 'Electrical Sensors/'];
fuentes = [base 'Electrical Sources/'];

src = agregar(modelo,[fuentes 'DC Voltage Source'],'Bus 24 V',[85 85 132 129], ...
    'v0',num2str(V,17));
rp = agregar(modelo,[elem 'Resistor'],'Resistencia de precarga',[215 83 270 129], ...
    'R',num2str(R,17));
cap = agregar(modelo,[elem 'Capacitor'],'Capacidad del bus',[336 83 387 129], ...
    'c',num2str(C,17),'c_unit','F','vc_specify','on','vc_priority','High','vc','0');
medv = agregar(modelo,[sensor 'Voltage Sensor'],'Medir bus',[430 40 482 82]);
tierra = red_fisica(modelo,elem,'precarga',160);
unir(modelo,src,'LConn',1,rp,'LConn',1);
unir(modelo,rp,'RConn',1,cap,'LConn',1);
unir(modelo,rp,'RConn',1,medv,'LConn',1);
unir(modelo,tierra,'LConn',1,src,'RConn',1);
unir(modelo,tierra,'LConn',1,cap,'RConn',1);
unir(modelo,tierra,'LConn',1,medv,'RConn',2);
medir(modelo,medv,'V','tension_bus',[541 46 596 75]);

orden = agregar(modelo,'simulink/Sources/Step','Cortar bobina J2',[35 312 120 343], ...
    'Time',num2str(t_corte,17),'Before',num2str(V,17),'After','0','SampleTime','0');
ps = agregar(modelo,['nesl_utility/Simulink-PS' newline 'Converter'], ...
    'Orden electrica',[155 308 196 343],'Unit','V');
exc = agregar(modelo,[fuentes 'Controlled Voltage' newline 'Source'], ...
    'Fuente de bobina',[225 301 275 352]);
rb = agregar(modelo,[elem 'Resistor'],'Resistencia caliente J2',[315 302 367 352], ...
    'R',num2str(Rcoil,17));
lb = agregar(modelo,[elem 'Inductor'],'Inductancia supuesta J2',[399 302 453 352], ...
    'l',num2str(L,17),'l_unit','H','i_L_specify','on','i_L_priority','High','i_L','0');
medi = agregar(modelo,[sensor 'Current Sensor'],'Medir bobina',[475 301 522 350]);
tierra = red_fisica(modelo,elem,'bobina',393);
unir(modelo,orden,'Outport',1,ps,'Inport',1);
unir(modelo,ps,'RConn',1,exc,'RConn',1);
unir(modelo,exc,'LConn',1,rb,'LConn',1);
unir(modelo,rb,'RConn',1,lb,'LConn',1);
unir(modelo,lb,'RConn',1,medi,'LConn',1);
unir(modelo,tierra,'LConn',1,exc,'RConn',2);
unir(modelo,tierra,'LConn',1,medi,'RConn',2);
medir(modelo,medi,'A','corriente_j2',[562 300 613 332]);

tf = max(1.5,t_corte + 0.3);
set_param(modelo,'Solver','ode23t','RelTol','1e-7','AbsTol','1e-9', ...
    'MaxStep','0.00025','StopTime',num2str(tf,17),'ReturnWorkspaceOutputs','on');
s = sim(modelo);
v = s.tension_bus;
i = s.corriente_j2;
v_teo = V*(1-exp(-v.Time/(R*C)));
i_teo = i_inf*(1-exp(-min(i.Time,t_corte)*Rcoil/L)).*exp(-max(i.Time-t_corte,0)*Rcoil/L);
errV = max(abs(v.Data-v_teo));
errI = max(abs(i.Data-i_teo));
assert(errV<2e-3 && errI<3e-3,'Contraste RC o RL fuera de tolerancia.');
alcance = find(v.Data >= p.pre_carga.fraccion_tension*V,1);
caida = find(i.Time >= t_corte & i.Data <= d.frenos.J2.I_min_A,1);
assert(~isempty(alcance) && ~isempty(caida));
resultado = struct('revision',p.revision,'version',version, ...
    'error_precarga_V',errV,'error_bobina_A',errI,'precarga_t95_s',v.Time(alcance), ...
    'corriente_bobina_en_regimen_A',max(i.Data), ...
    'tiempo_bajo_corriente_minima_s',i.Time(caida)-t_corte);
save_system(modelo,fullfile(ruta,[modelo '.slx']));
writetable(table(v.Time,v.Data,v_teo,'VariableNames',{'tiempo_s','bus_V','referencia_V'}), ...
    fullfile(ruta,'precarga_simscape.csv'));
writetable(table(i.Time,i.Data,i_teo,'VariableNames',{'tiempo_s','bobina_J2_A','referencia_A'}), ...
    fullfile(ruta,'bobina_simscape.csv'));
fid = fopen(fullfile(ruta,'verificacion_simscape.json'),'w','n','UTF-8');
assert(fid>0);
cerrarArchivo = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s\n',jsonencode(resultado,'PrettyPrint',true));
disp(resultado)
end

function h = agregar(modelo,origen,nombre,pos,varargin)
h = add_block(origen,[modelo '/' nombre],'Position',pos,'FontName','Times New Roman',varargin{:});
end

function tierra = red_fisica(modelo,elementos,nombre,y)
tierra = agregar(modelo,[elementos 'Electrical Reference'],[nombre ' referencia'],[154 y 181 y+28]);
solver = agregar(modelo,['nesl_utility/Solver' newline 'Configuration'],[nombre ' solver'],[264 y 313 y+39]);
unir(modelo,tierra,'LConn',1,solver,'RConn',1);
end

function medir(modelo,med,unidad,variable,pos)
ps = agregar(modelo,['nesl_utility/PS-Simulink' newline 'Converter'], ...
    [variable ' SI'],pos,'Unit',unidad);
ts = agregar(modelo,'simulink/Sinks/To Workspace',variable,pos+[105 0 128 0], ...
    'VariableName',variable,'SaveFormat','Timeseries');
unir(modelo,med,'RConn',1,ps,'LConn',1);
unir(modelo,ps,'Outport',1,ts,'Inport',1);
end

function unir(modelo,a,ta,ia,b,tb,ib)
pa = get_param(a,'PortHandles'); pb = get_param(b,'PortHandles');
add_line(modelo,pa.(ta)(ia),pb.(tb)(ib),'autorouting','on');
end
