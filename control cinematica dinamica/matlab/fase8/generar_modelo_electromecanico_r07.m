function resultado = generar_modelo_electromecanico_r07()
% Banco por bloques de J2 y balance de las seis juntas a partir del R07.
sistema = fileparts(fileparts(fileparts(mfilename('fullpath'))));
raiz = fileparts(sistema);
fuente = fullfile(raiz,'build','retencion_r07');
estudio = fullfile(sistema,'estudios','fase8');
p = jsondecode(fileread(fullfile(sistema,'modelos','fase8','parametros_r07.json')));
base = jsondecode(fileread(fullfile(fuente,'control_r07.json')));
res = jsondecode(fileread(fullfile(estudio,'resumen_electromecanico.json')));
assert(strcmp(p.revision,base.revision) && strcmp(res.sha256_urdf,base.sha256_urdf));
traza = readtable(fullfile(fuente,'control_nominal_r07.csv'));
balance = readtable(fullfile(estudio,'balance_nominal.csv'));
assert(isequal(traza.t_s,balance.t_s));

modelo = 'aether_electromecanica_r07';
if bdIsLoaded(modelo), close_system(modelo,0); end
load_system('simulink');
new_system(modelo);
cerrar = onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
env = get_param(modelo,'ModelWorkspace');
dt = p.control.periodo_s;
fin = floor(traza.t_s(end)/dt)*dt;
j = 2;
I = base.inercia_max_kg_m2(j);
assignin(env,'dt',dt);
assignin(env,'q0',traza.ref_q2_rad(1));
assignin(env,'v0',traza.ref_qd2_rad_s(1));
assignin(env,'kp',base.Kp_Nm_rad(j));
assignin(env,'kd',base.Kd_Nm_s_rad(j));
assignin(env,'limite',base.limites_Nm(j));
assignin(env,'inercia',I);
assignin(env,'feedforward',1);
assignin(env,'factor_inercia',1);
assignin(env,'serie_q',[traza.t_s traza.ref_q2_rad]);
assignin(env,'serie_v',[traza.t_s traza.ref_qd2_rad_s]);
assignin(env,'serie_par',[traza.t_s traza.par_id2_Nm]);
assignin(env,'serie_carga',[traza.t_s traza.par_id2_Nm-I*traza.ref_qdd2_rad_s2]);
assignin(env,'serie_electrica',[balance.t_s sum(balance{:,compose('entrada_J%d_W',1:6)},2)]);
assignin(env,'consumo_fijo',balance.frenos_W(1)+balance.aux_y_orugas_reposo_W(1));
assignin(env,'eta_convertidor',p.alimentacion.rendimiento_cccc);
assignin(env,'voc',p.alimentacion.voc_min_V);
assignin(env,'r_bat',p.alimentacion.resistencia_paquete_y_cable_ohm);
assignin(env,'tau_rc',p.pre_carga.resistencia_ohm*p.pre_carga.capacidad_bus_F);

fuentes = {'q','v','par','carga','electrica'};
for k = 1:numel(fuentes)
    nombre = fuentes{k};
    y = 40+60*(k-1);
    bloque('Sources/From Workspace',modelo,nombre,[35 y 145 y+32], ...
        'VariableName',['serie_' nombre],'SampleTime','dt','Interpolate','on');
end
bloque('Math Operations/Sum',modelo,'Error q',[195 34 224 74],'Inputs','+-');
bloque('Math Operations/Sum',modelo,'Error v',[195 96 224 136],'Inputs','+-');
bloque('Math Operations/Gain',modelo,'Proporcional',[259 40 332 68],'Gain','kp');
bloque('Math Operations/Gain',modelo,'Derivativo',[259 102 332 130],'Gain','kd');
bloque('Math Operations/Gain',modelo,'Par anticipado',[193 161 330 189],'Gain','feedforward');
bloque('Math Operations/Sum',modelo,'Orden de par',[378 90 411 143],'Inputs','+++');
bloque('Discontinuities/Saturation',modelo,'Limitar par',[455 103 532 132], ...
    'UpperLimit','limite','LowerLimit','-limite');
bloque('Math Operations/Sum',modelo,'Par neto',[569 100 595 146],'Inputs','+-');
bloque('Math Operations/Gain',modelo,'Aceleracion',[638 111 739 137], ...
    'Gain','1/(inercia*factor_inercia)');
bloque('Math Operations/Gain',modelo,'Delta v',[778 101 843 129],'Gain','dt');
bloque('Math Operations/Gain',modelo,'Aporte aceleracion',[778 167 872 193],'Gain','0.5*dt^2');
bloque('Math Operations/Gain',modelo,'Aporte velocidad',[778 215 872 241],'Gain','dt');
bloque('Math Operations/Sum',modelo,'Actualizar v',[902 96 932 134],'Inputs','++');
bloque('Math Operations/Sum',modelo,'Actualizar q',[902 161 932 219],'Inputs','+++');
bloque('Discrete/Unit Delay',modelo,'Estado v',[986 100 1049 132], ...
    'SampleTime','dt','InitialCondition','v0');
bloque('Discrete/Unit Delay',modelo,'Estado q',[986 174 1049 206], ...
    'SampleTime','dt','InitialCondition','q0');
aristas = {
    'q/1','Error q/1'; 'Estado q/1','Error q/2'; 'Error q/1','Proporcional/1';
    'v/1','Error v/1'; 'Estado v/1','Error v/2'; 'Error v/1','Derivativo/1';
    'par/1','Par anticipado/1'; 'Proporcional/1','Orden de par/1';
    'Derivativo/1','Orden de par/2'; 'Par anticipado/1','Orden de par/3';
    'Orden de par/1','Limitar par/1'; 'Limitar par/1','Par neto/1'; 'carga/1','Par neto/2';
    'Par neto/1','Aceleracion/1'; 'Aceleracion/1','Delta v/1';
    'Aceleracion/1','Aporte aceleracion/1'; 'Delta v/1','Actualizar v/1';
    'Estado v/1','Actualizar v/2'; 'Actualizar v/1','Estado v/1';
    'Estado v/1','Aporte velocidad/1'; 'Aporte velocidad/1','Actualizar q/1';
    'Aporte aceleracion/1','Actualizar q/2'; 'Estado q/1','Actualizar q/3';
    'Actualizar q/1','Estado q/1'
};
for k = 1:size(aristas,1), unir(modelo,aristas{k,1},aristas{k,2}); end
registrar(modelo,'Error q/1','error_q',[1100 173 1213 203]);

% Bus en régimen y precarga RC ideal. La potencia retorna a auxiliares en el balance.
bloque('Sources/Constant',modelo,'Frenos y auxiliares',[40 367 144 398],'Value','consumo_fijo');
bloque('Math Operations/Sum',modelo,'Potencia neta',[191 328 224 372],'Inputs','++');
bloque('Discontinuities/Saturation',modelo,'Descarga',[267 321 333 350], ...
    'UpperLimit','inf','LowerLimit','0');
bloque('Math Operations/Gain',modelo,'Potencia en bateria',[377 322 480 351],'Gain','1/eta_convertidor');
bloque('User-Defined Functions/Fcn',modelo,'Corriente en bateria',[530 320 651 350], ...
    'Expr','2*u/(voc+sqrt(voc^2-4*r_bat*u))');
bloque('User-Defined Functions/Fcn',modelo,'Tension en bateria',[704 320 835 350],'Expr','voc-r_bat*u');
bloque('Sources/Step',modelo,'Arranque precarga',[36 457 144 484], ...
    'Time','0','Before','0','After','1','SampleTime','dt');
bloque('Continuous/Transfer Fcn',modelo,'Precarga RC',[198 452 333 490], ...
    'Numerator','1','Denominator','[tau_rc 1]');
unir(modelo,'electrica/1','Potencia neta/1');
unir(modelo,'Frenos y auxiliares/1','Potencia neta/2');
unir(modelo,'Potencia neta/1','Descarga/1');
unir(modelo,'Descarga/1','Potencia en bateria/1');
unir(modelo,'Potencia en bateria/1','Corriente en bateria/1');
unir(modelo,'Corriente en bateria/1','Tension en bateria/1');
unir(modelo,'Arranque precarga/1','Precarga RC/1');
registrar(modelo,'Descarga/1','potencia_bus',[393 376 512 402]);
registrar(modelo,'Tension en bateria/1','tension_bat',[879 321 997 348]);
registrar(modelo,'Precarga RC/1','precarga',[386 460 486 484]);

set_param(modelo,'Solver','ode4','FixedStep','dt','StopTime',num2str(fin,17), ...
    'ReturnWorkspaceOutputs','on');
nom = sim(modelo);
error = nom.error_q;
rms_j2 = rad2deg(sqrt(mean(error.Data.^2)));
rms_python = res.casos.nominal.control_diagonal.pd_ff.rms_deg(j);
assert(abs(rms_j2-rms_python)<1e-4,'Discrepancia de error articular entre Simulink y Python.');
v = nom.tension_bat;
ref = interp1(balance.t_s,balance.bateria_V,v.Time);
assert(max(abs(v.Data-ref))<1e-3,'Discrepancia de tensión en batería.');
carga = nom.precarga;
assert(max(abs(carga.Data - (1-exp(-carga.Time/(p.pre_carga.resistencia_ohm*p.pre_carga.capacidad_bus_F)))))<1e-5);
save_system(modelo,fullfile(estudio,[modelo '.slx']));
resultado = struct('rms_J2_deg',rms_j2,'error_tension_max_V',max(abs(v.Data-ref)), ...
    'version',version,'revision',p.revision);
disp(resultado)
end

function ruta = bloque(tipo,sistema,nombre,posicion,varargin)
ruta = [sistema '/' nombre];
add_block(['simulink/' tipo],ruta,'Position',posicion,varargin{:});
end

function unir(modelo,salida,entrada)
add_line(modelo,salida,entrada,'autorouting','on');
end

function registrar(modelo,salida,nombre,posicion)
bloque('Sinks/To Workspace',modelo,nombre,posicion,'VariableName',nombre,'SaveFormat','Timeseries');
unir(modelo,salida,[nombre '/1']);
end
