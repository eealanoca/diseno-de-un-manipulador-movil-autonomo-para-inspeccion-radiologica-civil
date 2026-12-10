function resumen = simscape_termica_e03()
% Contraste de la red de dos capacidades usando bloques térmicos Foundation.
fuente=fileparts(mfilename('fullpath'));
out=fullfile(fileparts(fuente),'estudios','e03');
datos=jsondecode(fileread(fullfile(out,'termica_e03.json')));
modelo='aether_termica_e03';
if bdIsLoaded(modelo), close_system(modelo,0); end
load_system('simulink'); load_system('fl_lib'); load_system('nesl_utility');
new_system(modelo);
cerrar=onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
Simulink.fileGenControl('set','CacheFolder',fullfile(tempdir,'aether-e03-termica'), ...
    'CodeGenFolder',fullfile(tempdir,'aether-e03-termica'),'createDir',true);
term='fl_lib/Thermal/';
elem=[term 'Thermal Elements/'];
libsrc=[term 'Thermal Sources/'];
j=bloque(modelo,[elem 'Thermal Mass'],'Carcasa U1',[385 235 435 281], ...
    'mass','masa_c','sp_heat','cc / masa_c','T_specify','on','T_priority','High','T','T0c');
k=bloque(modelo,[elem 'Thermal Mass'],'Disipador HBL210',[530 235 580 281], ...
    'mass','masa_s','sp_heat','cs / masa_s','T_specify','on','T_priority','High','T','T0s');
r=bloque(modelo,[elem 'Thermal Resistance'],'Interfaz PH01',[444 153 497 190], ...
    'resistance','rcs');
a=bloque(modelo,[elem 'Variable Thermal Resistance'],'Disipador y aire',[605 144 662 194]);
q=bloque(modelo,[libsrc 'Controlled Heat Flow Rate Source'],'Pérdidas de U1',[270 140 330 195]);
t=bloque(modelo,[libsrc 'Temperature Source'],'Aire de entrada',[731 222 779 261], ...
    'temperature','Ta');
ref=bloque(modelo,[elem 'Thermal Reference'],'Referencia térmica',[772 71 812 100]);
sol=bloque(modelo,['nesl_utility/Solver' newline 'Configuration'],'Solver físico',[738 312 793 357]);
sensor=bloque(modelo,[term 'Thermal Sensors/Temperature Sensor'],'Carcasa medida',[467 48 518 90]);
rc=conv(modelo,'Simulink-PS','Resistencia en K por W','K/W',[526 106 570 124]);
qc=conv(modelo,'Simulink-PS','Potencia en W','W',[188 104 227 122]);
tc=conv(modelo,'PS-Simulink','Carcasa en K','K',[580 47 622 73]);
pc=bloque(modelo,'simulink/Sources/Step','Demanda de salida',[36 91 85 138], ...
    'Time','t_cambio_potencia','Before','pot_ini','After','pot_fin','SampleTime','0');
rs=bloque(modelo,'simulink/Sources/Step','Flujo en aletas',[353 95 402 127], ...
    'Time','t_cambio_aire','Before','res_ini','After','res_fin','SampleTime','0');
tra=bloque(modelo,'simulink/Sinks/To Workspace','Temperatura registrada',[684 44 752 76], ...
    'VariableName','Tcaso','SaveFormat','Timeseries');
uni(modelo,pc,'Outport',1,qc,'Inport',1);
uni(modelo,qc,'RConn',1,q,'RConn',1);
uni(modelo,q,'LConn',1,j,'LConn',1);
uni(modelo,q,'RConn',2,t,'LConn',1);
uni(modelo,j,'LConn',1,r,'LConn',1);
uni(modelo,r,'RConn',1,k,'LConn',1);
uni(modelo,k,'LConn',1,a,'LConn',1);
uni(modelo,rs,'Outport',1,rc,'Inport',1);
uni(modelo,rc,'RConn',1,a,'LConn',2);
uni(modelo,a,'RConn',1,t,'LConn',1);
uni(modelo,t,'LConn',1,sol,'RConn',1);
uni(modelo,j,'LConn',1,sensor,'LConn',1);
uni(modelo,sensor,'RConn',1,ref,'LConn',1);
uni(modelo,sensor,'RConn',2,tc,'LConn',1);
uni(modelo,tc,'Outport',1,tra,'Inport',1);
set_param(modelo,'Solver','ode23t','MaxStep','0.25','RelTol','1e-8', ...
    'AbsTol','1e-8','ReturnWorkspaceOutputs','on');

ta=273.15+datos.temperatura_ambiente_C;
rcs=datos.resistencia_interfaz_K_W;
cc=datos.capacidad_carcasa_J_K; cs=datos.capacidad_disipador_J_K;
qnom=datos.perdidas_nominales_W; qsens=datos.perdidas_sensibilidad_W;
t0=ta+qsens*(0.92*1.15);
ts0=t0-rcs*qsens;
qcorte=qsens*datos.potencia_reducida_W/datos.potencia_salida_W;
% Caso, inicio de carcasa/disipador, pérdidas antes/después, camino a aire,
% cambios de flujo/potencia y extensión temporal. Resistencias en K/W.
casos={
  'nominal',ta,ta,qnom,qnom,.92-rcs,.92-rcs,2000,2000,1600;
  'fallo',t0,ts0,qsens,qcorte,.92*1.15-rcs,3.90*1.15-rcs,5,6,6000};
env=get_param(modelo,'ModelWorkspace');
vars={'Ta',ta;'cc',cc;'cs',cs;'masa_c',0.12;'masa_s',0.15;'rcs',rcs};
for i=1:size(vars,1), assignin(env,vars{i,1},vars{i,2}); end
resumen=struct('matlab',version);
for c=1:size(casos,1)
    d=casos(c,:);
    fprintf('Simscape térmico, %s\n',d{1});
    fields={'T0c','T0s','pot_ini','pot_fin','res_ini','res_fin','t_cambio_aire','t_cambio_potencia'};
    for i=1:numel(fields), assignin(env,fields{i},d{i+1}); end
    set_param(modelo,'StopTime',num2str(d{10}));
    simout=sim(modelo);
    temp=simout.Tcaso.Data(:)-273.15;
    tiempo=simout.Tcaso.Time(:);
    assert(abs(temp(1)-(d{2}-273.15))<1e-6,'Temperatura inicial de carcasa incorrecta.');
    writetable(table(tiempo,temp,'VariableNames',{'t_s','carcasa_C'}), ...
        fullfile(out,['simscape_termica_' d{1} '.csv']));
    resumen.([d{1} '_final_C'])=temp(end);
    resumen.([d{1} '_max_C'])=max(temp);
    if c==2
        save_system(modelo,fullfile(out,[modelo '.slx']));
        try
            print(['-s' modelo],'-dpng','-r170',fullfile(out,'diagrama_termico_e03.png'));
        catch resultado
            warning('AETHER:Diagrama', 'Exportación gráfica: %s', resultado.message);
        end
    end
end
assert(abs(resumen.nominal_final_C-datos.con_disipador_25ms_nominal_C)<0.05,'Régimen nominal fuera de tolerancia.');
assert(abs(resumen.fallo_max_C-datos.temperatura_pico_fallo_C)<0.05,'Pico de fallo fuera de tolerancia.');
assert(abs(resumen.fallo_final_C-datos.temperatura_pasiva_C)<0.10,'Régimen pasivo fuera de tolerancia.');
archivo=fopen(fullfile(out,'simscape_termica_e03.json'),'w');
assert(archivo>=0);
fprintf(archivo,'%s\n',jsonencode(resumen,PrettyPrint=true));
fclose(archivo);
disp(resumen)
end

function h=bloque(m,origen,n,p,varargin)
h=add_block(origen,[m '/' n],'Position',p,'FontName','Times New Roman',varargin{:});
end
function h=conv(m,t,n,u,p)
h=bloque(m,['nesl_utility/' t newline 'Converter'],n,p,'Unit',u);
end
function uni(m,a,ta,ia,b,tb,ib)
pa=get_param(a,'PortHandles'); pb=get_param(b,'PortHandles');
add_line(m,pa.(ta)(ia),pb.(tb)(ib),'autorouting','on');
end
