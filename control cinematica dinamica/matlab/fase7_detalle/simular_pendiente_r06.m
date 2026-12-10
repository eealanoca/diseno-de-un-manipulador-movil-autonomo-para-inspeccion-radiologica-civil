function resultado = simular_pendiente_r06(directorio, serie)
% Corte eléctrico con Simscape Foundation. Dos ejes de oruga independientes
% acoplados por adherencia longitudinal a la masa del conjunto en estiba.
if nargin<2, serie='R06'; end
serie=lower(char(serie));
datos=jsondecode(fileread(fullfile(directorio,['propiedades_' serie '.json'])));
transporte=jsondecode(fileread(fullfile(directorio,['transporte_' serie '.json'])));
freno=jsondecode(fileread(fullfile(directorio,['frenos_orugas_' serie '.json'])));

m=transporte.masa_estiba_kg;
radio=datos.ejes_oruga.radio_m;
via=datos.ejes_oruga.via_m;
com=transporte.com_estiba_m(:).';
g=9.80665;
v0=transporte.velocidad_recta_m_s;
bom=readtable(fullfile(directorio,['bom_' serie '.csv']),'TextType','string');
% Se refleja la masa de la banda que circula a xdot y se cotan las masas
% rotantes por su radio exterior; se excluyen masa del estator y bastidor.
masas_banda=zeros(1,2); inercias=zeros(1,2);
for i=1:2
    lado=char("ID"); lado=lado(i);
    banda=startsWith(bom.id,["EL"+lado,"PE"+lado,"PA"+lado,"TO"+lado]);
    ruedas=startsWith(bom.id,["TG03"+lado,"TG04"+lado,"TG10"+lado]);
    masas_banda(i)=sum(bom.masa_kg(banda));
    % Rodillos expresados en el eje motriz. La inercia de un aro equivale
    % a m*r^2 incluso si el radio del rodillo es menor que el motriz.
    inercias(i)=radio^2*(masas_banda(i)+sum(bom.masa_kg(ruedas)));
end
if isfield(freno,'inercia_adicional_eje_kg_m2')
    inercias=inercias+freno.inercia_adicional_eje_kg_m2(:).';
end
assert(m>0 && radio>0 && via>0 && all(inercias>0) && all(abs(com(2))<via/2));
assert(freno.par_estatico_Nm>=freno.par_dinamico_Nm && freno.par_dinamico_Nm>0);
assert(all([freno.retardo_nom_s freno.retardo_adverso_s]>=0) && ...
       all([freno.rampa_nom_s freno.rampa_adversa_s]>0));
if isfield(freno,'velocidad_referencia_catalogo_rpm')
    v_catalogo=min(v0,freno.velocidad_referencia_catalogo_rpm*pi*radio/30);
else
    v_catalogo=min(v0,100*pi*radio/30);
end
% Columnas: ángulo (positivo en bajada), mu estática, mu cinética, activo I,
% activo D, aplicación adversa, resistencia a rodadura, velocidad inicial y
% multiplicador de sensibilidad de par respecto a la cota de diseño OEM.
casos={
    'bajada_nominal',           [ 5 .55 .44 1 1 0 0 v0 1];
    'subida_nominal',           [-5 .55 .44 1 1 0 0 v0 1];
    'bajada_cierre_lento',      [ 5 .55 .44 1 1 1 0 v0 1];
    'bajada_fallo_un_freno',    [ 5 .55 .44 1 0 0 0 v0 1];
    'bajada_baja_adherencia',   [ 5 .07 .055 1 1 1 0 v0 1];
    'bajada_sin_frenos',        [ 5 .55 .44 0 0 0 transporte.coef_rodadura v0 1];
    'bajada_punto_catalogo',    [ 5 .55 .44 1 1 0 0 v_catalogo 1];
    'bajada_par_reducido',      [ 5 .55 .44 1 1 1 0 v0 .87];
};
modelo=['aether_pendiente_' serie];
if bdIsLoaded(modelo), close_system(modelo,0); end
load_system('simulink'); load_system('fl_lib'); load_system('nesl_utility');
new_system(modelo);
cerrar=onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
set_param(modelo,'StopTime','4','Solver','ode15s','MaxStep','0.002', ...
    'RelTol','1e-7','AbsTol','1e-9','ReturnWorkspaceOutputs','on');
env=get_param(modelo,'ModelWorkspace');
assignin(env,'inercias',inercias);
assignin(env,'masa',m);
assignin(env,'radio',radio);

base=red_fisica(modelo,'Base','translational',625,120,'masa','v_inicial');
izq=red_fisica(modelo,'Oruga I','rotational',625,355,'inercias(1)','v_inicial/radio');
der=red_fisica(modelo,'Oruga D','rotational',625,590,'inercias(2)','v_inicial/radio');
reloj=add_block('simulink/Sources/Clock',[modelo '/Tiempo desde el corte'], ...
    'Position',[34 126 75 149]);
param=add_block('simulink/Sources/Constant',[modelo '/Pendiente frenos y piso'], ...
    'Value','configuracion','VectorParams1D','off','Position',[30 251 108 282]);
ley=add_block('simulink/User-Defined Functions/MATLAB Function',[modelo '/Frenado y adherencia'], ...
    'Position',[270 130 475 290]);
rt=sfroot;
grafico=rt.find('-isa','Stateflow.EMChart','Path',[modelo '/Frenado y adherencia']);
fuente=fileread([mfilename('fullpath') '.m']);
inicio=strfind(fuente,[newline 'function [fx,tIzq,tDer,canales] = acoplamiento']);
assert(isscalar(inicio),'No se encontró una única definición de adherencia.');
grafico.Script=fuente(inicio+1:end);
unir(modelo,puerto(reloj,'Outport',1),puerto(ley,'Inport',1));
unir(modelo,base.velocidad,puerto(ley,'Inport',2));
unir(modelo,izq.velocidad,puerto(ley,'Inport',3));
unir(modelo,der.velocidad,puerto(ley,'Inport',4));
unir(modelo,puerto(param,'Outport',1),puerto(ley,'Inport',5));
unir(modelo,puerto(ley,'Outport',1),base.fuente);
unir(modelo,puerto(ley,'Outport',2),izq.fuente);
unir(modelo,puerto(ley,'Outport',3),der.fuente);
registrar(modelo,puerto(ley,'Outport',4),'Balance','balance',[525 780 610 810]);
registrar(modelo,base.posicion,'Distancia','posicion',[990 193 1080 219]);
registrar(modelo,base.velocidad,'Rapidez','velocidad',[990 125 1080 151]);
registrar(modelo,izq.velocidad,'Rapidez I','omega_izq',[990 371 1080 397]);
registrar(modelo,der.velocidad,'Rapidez D','omega_der',[990 607 1080 633]);

resultados=cell(1,size(casos,1));
for i=1:size(casos,1)
    c=casos{i,2};
    [personalizada,inicial]=parametros(c,m,radio,via,com,g,freno);
    assignin(env,'configuracion',personalizada);
    assignin(env,'v_inicial',inicial);
    fprintf('Corte en pendiente: %s\n',casos{i,1});
    s=sim(modelo);
    resultados{i}=evaluar(s,casos{i,1},c,personalizada,inercias,m,via,com, ...
        transporte.semi_apoyo_m(1),directorio,serie);
end
resultados=[resultados{:}];
[personalizada,inicial]=parametros(casos{1,2},m,radio,via,com,g,freno);
assignin(env,'configuracion',personalizada);
assignin(env,'v_inicial',inicial);
save_system(modelo,fullfile(directorio,[modelo '.slx']));
assert(all([resultados.error_balance_energia_J]<0.025), ...
    'El balance de energía discrepa de las reacciones simuladas.');
criterios=struct('detencion_nominal_ambos_sentidos',all([resultados([1 2]).se_detiene_longitudinalmente]), ...
    'detencion_cierre_lento',resultados(3).se_detiene_longitudinalmente, ...
    'detencion_en_punto_catalogo',resultados(7).se_detiene_longitudinalmente, ...
    'detencion_con_par_reducido_y_cierre_lento',resultados(8).se_detiene_longitudinalmente, ...
    'reserva_apoyo_en_ensayos_nominales_y_cierre_lento',all([resultados([1 2 3 7]).margen_minimo_apoyo_mm]>0));
resultado=struct('revision', datos.revision, 'modelo',[modelo '.slx'],'version_matlab',version, ...
    'masa_traslado_kg',m,'centro_masa_estiba_m',com,'masa_banda_por_oruga_kg',masas_banda, ...
    'inercia_rotante_por_oruga_kg_m2',inercias,'radio_m',radio,'via_m',via, ...
    'capacidad_dinamica_por_freno_Nm',freno.par_dinamico_Nm, ...
    'capacidad_estatica_por_freno_Nm',freno.par_estatico_Nm, ...
    'velocidad_nominal_rpm',v0/radio*30/pi,'velocidad_en_punto_catalogo_m_s',v_catalogo, ...
    'umbral_velocidad_parada_m_s',.003,'umbral_deriva_ultimo_segundo_m',.003, ...
    'corte_al_inicio',true,'par_motriz_Nm',0,'criterios',criterios,'casos',resultados, ...
    'alcance','Movimiento longitudinal y giro de cada piñón. La guiñada restringida y el plano rígido requieren contraste con el prototipo.');
archivo=fopen(fullfile(directorio,['resumen_pendiente_' serie '.json']),'w');
assert(archivo>=0);
fprintf(archivo,'%s\n',jsonencode(resultado,PrettyPrint=true));
fclose(archivo);
disp(struct2table(resultados));
end

function [p,v]=parametros(c,m,radio,via,com,g,freno)
angulo=deg2rad(c(1));
normal=m*g*cos(angulo)*([.5 .5]+com(2)/via*[1 -1]);
retardo=freno.retardo_nom_s; rampa=freno.rampa_nom_s;
if c(6), retardo=freno.retardo_adverso_s; rampa=freno.rampa_adversa_s; end
p=[m*g*sin(angulo),radio,normal,c(2),c(3),c(7),retardo,rampa, ...
    c(9)*freno.par_dinamico_Nm,c(9)*freno.par_estatico_Nm,c(4),c(5)];
v=c(8);
end

function r=evaluar(s,id,c,p,J,m,via,com,semi_apoyo,directorio,serie)
t=(0:.001:4).';
x=muestrear(s.posicion,t); v=muestrear(s.velocidad,t);
w=[muestrear(s.omega_izq,t) muestrear(s.omega_der,t)];
b=muestrear(s.balance,t);
assert(abs(v(1)-c(8))<1e-7 && max(abs(w(1,:)*p(2)-c(8)))<1e-7, ...
    'Los objetivos iniciales de velocidad no se cumplieron.');
assert(max(abs(b(:,1:2)-v+w*p(2)),[],'all')<1e-5, ...
    'Los sensores y el acoplamiento no concuerdan.');
rapido=find([true; abs(v(2:end))>.003],1,'last');
se_detiene=rapido<find(t>=3,1) && max(abs(x(t>=3)-x(end)))<.003;
parada=NaN; avance=NaN;
if se_detiene, parada=t(rapido+1); avance=x(rapido+1)-x(1); end
pre_freno=t<p(8)-.001;
assert(all(abs(b(pre_freno,5:6))<1e-8,'all'),'Se aplicó par antes del retardo.');
theta=deg2rad(c(1));
gx=9.80665*sin(theta); gz=9.80665*cos(theta);
cop=com(1)+com(3)*(gx-b(:,8)/m)/gz;
momento=via/2*(b(:,3)-b(:,4));
frenos_disipados=trapz(t,w.*b(:,5:6));
suelo_disipa=trapz(t,sum(b(:,1:2).*b(:,3:4),2));
roll_disipa=trapz(t,v.*b(:,7));
energia=.5*(m*v.^2+w.^2*J(:));
error_energia=abs(energia(end)-energia(1)-p(1)*(x(end)-x(1))+ ...
    sum(frenos_disipados)+suelo_disipa+roll_disipa);
assert(all(frenos_disipados>=-1e-8) && suelo_disipa>=-1e-8, ...
    'La disipación virtual debe ser no negativa.');
cap_estatica=sum(min(p(12:13)*p(11)/p(2),p(5)*p(3:4)));
r=struct('caso',id,'pendiente_deg',c(1),'v_inicial_m_s',v(1), ...
    'retardo_s',p(8),'rampa_s',p(9),'coef_rodadura',c(7), ...
    'mu_estatica',c(2),'mu_cinetica',c(3),'frenos_activos',logical(c(4:5)), ...
    'velocidad_final_m_s',v(end),'desplazamiento_final_m',x(end)-x(1), ...
    'se_detiene_longitudinalmente',se_detiene,'tiempo_parada_s',parada, ...
    'distancia_parada_m',avance,'deriva_ultimo_segundo_m',max(abs(x(t>=3)-x(end))), ...
    'velocidad_max_m_s',max(abs(v)), 'deslizamiento_pico_m_s',max(abs(b(:,1:2)),[],1), ...
    'velocidad_pico_eje_rpm',max(abs(w),[],1)*30/pi, ...
    'par_dinamico_disponible_Nm',p(10), 'par_estatico_disponible_Nm',p(11), ...
    'par_pico_freno_Nm',max(abs(b(:,5:6)),[],1), ...
    'margen_minimo_apoyo_mm',1000*min(semi_apoyo-abs(cop)), ...
    'momento_guinada_restringida_pico_Nm',max(abs(momento)), ...
    'energia_por_freno_J',frenos_disipados,'energia_deslizamiento_J',suelo_disipa, ...
    'error_balance_energia_J',error_energia,'capacidad_estatica_N',cap_estatica, ...
    'demanda_pendiente_N',abs(p(1)), ...
    'factor_retencion_estatica',cap_estatica/max(abs(p(1)),eps));
etiquetas={'t_s','x_m','v_m_s','omega_I_rad_s','omega_D_rad_s','slip_I_m_s','slip_D_m_s', ...
    'adherencia_I_N','adherencia_D_N','freno_I_Nm','freno_D_Nm','rodadura_N', ...
    'fuerza_neta_N','centro_presion_x_m','momento_guinada_Nm'};
writetable(array2table([t x v w b cop momento],'VariableNames',etiquetas), ...
    fullfile(directorio,['pendiente_' id '_' serie '.csv']));
end

function y=muestrear(r,t)
[instantes,i]=unique(r.Time,'last');
valores=squeeze(r.Data);
if size(valores,1)~=numel(r.Time), valores=valores.'; end
y=interp1(instantes,valores(i,:),t,'linear');
end

function salida=red_fisica(modelo,id,dominio,x,y,valor,obj_inicial)
base='fl_lib/Mechanical/';
if strcmp(dominio,'translational')
    libreria=[base 'Translational Elements/'];
    elemento='Mass'; propiedad='mass';
    variable='v'; referencia='Mechanical Translational Reference';
    fuente='Ideal Force Source'; sensor='Ideal Translational Motion Sensor';
    unidad='N'; unidad_vel='m/s';
else
    libreria=[base 'Rotational Elements/'];
    elemento='Inertia'; propiedad='inertia';
    variable='w'; referencia='Mechanical Rotational Reference';
    fuente='Ideal Torque Source'; sensor='Ideal Rotational Motion Sensor';
    unidad='N*m'; unidad_vel='rad/s';
end
cons=add_block([libreria referencia],[modelo '/' id ' referencia'], ...
    'Position',[x+100 y+102 x+141 y+137]);
iner=add_block([libreria elemento],[modelo '/' id ' ' elemento], ...
    propiedad,valor,[variable '_specify'],'on',variable,obj_inicial, ...
    'Position',[x+132 y-84 x+179 y-51]);
act=add_block([base 'Mechanical Sources/' fuente],[modelo '/' id ' fuerza o par'], ...
    'Position',[x y x+48 y+51]);
med=add_block([base 'Mechanical Sensors/' sensor],[modelo '/' id ' movimiento'], ...
    'Position',[x+185 y x+236 y+51]);
if strcmp(dominio,'rotational'), set_param(med,'position_port','false'); end
solver=add_block(['nesl_utility/Solver' newline 'Configuration'], ...
    [modelo '/' id ' solver'], 'Position',[x y+85 x+49 y+129]);
conversor=add_block(['nesl_utility/Simulink-PS' newline 'Converter'],[modelo '/' id ' entrada SI'], ...
    'Unit',unidad,'Position',[x-67 y+1 x-32 y+27]);
unir(modelo,puerto(conversor,'RConn',1),puerto(act,'RConn',1));
nodo=puerto(iner,'LConn',1); tierra=puerto(cons,'LConn',1);
unir(modelo,nodo,puerto(act,'LConn',1));
unir(modelo,nodo,puerto(med,'LConn',1));
unir(modelo,tierra,puerto(act,'RConn',2));
unir(modelo,tierra,puerto(med,'RConn',1));
unir(modelo,tierra,puerto(solver,'RConn',1));
salida=struct('fuente',puerto(conversor,'Inport',1), ...
    'velocidad',medir(modelo,puerto(med,'RConn',2),[id ' velocidad SI'],unidad_vel,[x+270 y x+310 y+28]));
if strcmp(dominio,'translational')
    salida.posicion=medir(modelo,puerto(med,'RConn',3),[id ' distancia SI'],'m',[x+265 y+74 x+310 y+102]);
end
end

function salida=medir(modelo,origen,id,unidad,pos)
ps=add_block(['nesl_utility/PS-Simulink' newline 'Converter'],[modelo '/' id], ...
    'Unit',unidad,'Position',pos);
unir(modelo,origen,puerto(ps,'LConn',1));
salida=puerto(ps,'Outport',1);
end

function registrar(modelo,origen,id,variable,pos)
dest=add_block('simulink/Sinks/To Workspace',[modelo '/' id ' registro'], ...
    'VariableName',variable,'SaveFormat','Timeseries','Position',pos);
unir(modelo,origen,puerto(dest,'Inport',1));
end

function h=puerto(b,tipo,i)
puertos=get_param(b,'PortHandles');
assert(numel(puertos.(tipo))>=i,'Falta puerto %s(%d) en %s.',tipo,i,getfullname(b));
h=puertos.(tipo)(i);
end

function unir(modelo,a,b)
add_line(modelo,a,b,'autorouting','on');
end

function [fx,tIzq,tDer,canales] = acoplamiento(t,v,wIzq,wDer,p)
% Modelo continuo de fricción. Cada contacto transmite fuerzas opuestas
% como una pareja F/-F y se regulariza cerca de velocidad relativa nula.
p=reshape(p,1,13);
pendiente=p(1); radio=p(2); normal=p(3:4);
mu_s=p(5); mu_k=p(6); cr=p(7);
retardo=p(8); rampa=p(9); par_k=p(10); par_s=p(11);
activos=p(12:13);
w=[wIzq wDer];
slip=v-radio*w;
mu=mu_k+(mu_s-mu_k)*exp(-(slip/.015).^2);
fuerza=normal.*mu.*tanh(slip/.0005);
fase=min(1,max(0,(t-retardo)/rampa));
par=fase*activos.*(par_k+(par_s-par_k)*exp(-(w/.10).^2)).*tanh(w/.002);
rodadura=cr*sum(normal)*tanh(v/.001);
fx=pendiente-sum(fuerza)-rodadura;
torque=radio*fuerza-par;
tIzq=torque(1); tDer=torque(2);
canales=[slip fuerza par rodadura fx];
end
