function resultados = simular_fallos_e02()
% Redes físicas CC de Simscape y dos protecciones enclavadas de Simulink.
local=fileparts(mfilename('fullpath'));
raiz=fileparts(fileparts(fileparts(local)));
elect=fullfile(raiz,'electrical system');
p=jsondecode(fileread(fullfile(elect,'e02','configuracion_e02.json')));
dest=fullfile(elect,'estudios','e02');
if ~isfolder(dest), mkdir(dest); end
modelo='aether_fallos_e02';
if bdIsLoaded(modelo), close_system(modelo,0); end
load_system('simulink'); load_system('fl_lib'); load_system('nesl_utility');
new_system(modelo);
cerrar=onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
ele='fl_lib/Electrical/Electrical Elements/';
sens='fl_lib/Electrical/Electrical Sensors/';
src=bloque(modelo,['fl_lib/Electrical/Electrical Sources/Controlled Voltage' newline 'Source'], ...
    'Fuente equivalente',[280 110 330 158]);
med=bloque(modelo,[sens 'Current Sensor'],'Corriente de circuito',[387 111 437 159]);
cable=modelo;
r=bloque(cable,[ele 'Resistor'],'Resistencia fuente y arnes',[490 113 541 155],'R','r_linea');
sw=bloque(cable,[ele 'Variable Resistor'],'Apertura fisica de BMS o fusible',[605 110 658 155]);
carga=bloque(cable,[ele 'Variable Resistor'],'Carga y falla',[726 111 778 161]);
tierra=bloque(cable,[ele 'Electrical Reference'],'0 V',[330 207 364 237]);
solver=bloque(cable,['nesl_utility/Solver' newline 'Configuration'],'Solver fisico',[410 197 470 235]);
ps=conv(cable,'Simulink-PS','Fuente V','V',[220 74 265 102]);
psc=conv(cable,'Simulink-PS','R de carga','Ohm',[658 48 709 75]);
psr=conv(cable,'Simulink-PS','R de proteccion','Ohm',[536 57 578 84]);
sensor=conv(cable,'PS-Simulink','Corriente SI','A',[441 280 494 311]);
uni(cable,src,'LConn',1,med,'LConn',1);
uni(cable,med,'RConn',2,r,'LConn',1);
uni(cable,r,'RConn',1,sw,'LConn',2);
uni(cable,sw,'RConn',1,carga,'LConn',2);
uni(cable,tierra,'LConn',1,src,'RConn',2);
uni(cable,tierra,'LConn',1,carga,'RConn',1);
uni(cable,tierra,'LConn',1,solver,'RConn',1);
uni(cable,ps,'RConn',1,src,'RConn',1);
uni(cable,psc,'RConn',1,carga,'LConn',1);
uni(cable,psr,'RConn',1,sw,'LConn',1);
uni(cable,med,'RConn',1,sensor,'LConn',1);
mv=bloque(cable,[sens 'Voltage Sensor'],'Voltaje en la carga',[795 146 848 189]);
u=conv(cable,'PS-Simulink','Voltaje SI','V',[885 143 927 171]);
uni(cable,sw,'RConn',1,mv,'LConn',1);
uni(cable,tierra,'LConn',1,mv,'RConn',2);
uni(cable,mv,'RConn',1,u,'LConn',1);
rlo=bloque(cable,'simulink/Sources/Step','Insercion de falla resistiva',[546 26 649 53], ...
    'Time','evento','Before','r_nom','After','r_falla','SampleTime','dt');
uni(cable,rlo,'Outport',1,psc,'Inport',1);
z=bloque(cable,'simulink/Discrete/Zero-Order Hold','Muestreo de protecciones',[589 278 648 311],'SampleTime','dt');
uni(cable,sensor,'Outport',1,z,'Inport',1);
prot=chart(cable,'Umbrales y curva tiempo corriente',[725 251 857 420],fileread(fullfile(local,'logica_proteccion_e02.m')));
demora=bloque(cable,'simulink/Discrete/Unit Delay','Demora de deteccion',[658 279 701 311],'SampleTime','dt');
uni(cable,z,'Outport',1,demora,'Inport',1);
uni(cable,demora,'Outport',1,prot,'Inport',1);
cconst(cable,prot,2,'config','cfg',352);
cconst(cable,prot,3,'Indices de corriente','xcur',394);
cconst(cable,prot,4,'Tiempos de apertura','tcur',436);
uni(cable,prot,'Outport',1,psr,'Inport',1);
fuente=chart(cable,'Regulador y limite de corriente',[52 65 173 137], ...
    sprintf(['function v=voltaje(r,rp,datos,t)\n' ...
    'v=min(datos(1),datos(2)*(r+rp+datos(3)));\n' ...
    'if datos(4)>0 && t>=datos(5) && rp<1 && mod(t-datos(5),datos(6))>=datos(7)\n' ...
    '   v=0;\nend\nend\n']));
uni(cable,rlo,'Outport',1,fuente,'Inport',1);
uni(cable,prot,'Outport',1,fuente,'Inport',2);
cconst(cable,fuente,3,'Fuente e ILIM','param_src',154);
clock=bloque(cable,'simulink/Sources/Digital Clock','Reloj de recuperacion',[45 193 107 215], ...
    'SampleTime','dt');
uni(cable,clock,'Outport',1,fuente,'Inport',4);
uni(cable,fuente,'Outport',1,ps,'Inport',1);
registrar(cable,z,1,'corriente',[881 263 963 284]);
registrar(cable,u,1,'v_carga',[985 140 1070 165]);
registrar(cable,prot,2,'bms',[913 307 982 331]);
registrar(cable,prot,3,'fusible',[913 349 982 374]);
registrar(cable,prot,4,'dosis',[913 392 982 416]);
registrar(cable,prot,5,'efuse',[913 439 982 463]);

f=p.proteccion_sim;
red=p.convertidor;
mini=f.curva_mini;
cmin=mini.min_s(:); cmax=mini.max_s(:);
% Caso, lado, BMS disponible, resistencia de falla, fusible, periodo y fin.
casos={
 'primario_sobrecarga',1,1,.36,30,.0005,.55;
 'primario_corto',1,1,.012,30,.00002,.015;
 'primario_corto_bms_fallado',1,0,.012,30,.00005,.25;
 'rama_sobrecarga',2,0,2.34,5,.0005,5.3;
 'rama_corto',2,0,.022,5,.0001,.70;
 'rama_corto_limite_bajo',3,0,.022,5,.0001,.85;
 'rama_corto_selectivo_rapido',4,2,.022,5,.0005,3.45;
 'rama_corto_selectivo_lento',5,2,.022,5,.0005,3.45
};
env=get_param(modelo,'ModelWorkspace');
resultados=struct([]);
for j=1:size(casos,1)
    a=casos(j,:);
    secundario=a{2}~=1;
    dt=a{6}; tf=a{7};
    evento=.005; if dt>=.0001, evento=.10; end
    Vf=f.e_pack_V; Rf=f.r_pack_ohm; Imax=1e5;
    tcur=f.curva_mrbf_sensibilidad.tiempo_s;
    xcur=f.curva_mrbf_sensibilidad.multiplo;
    if secundario
        Vf=red.salida_V; Rf=.028;
        if a{2}==2, indice=2; else, indice=1; end
        Imax=(red.corriente_salida_A)*red.ilim_multiplicadores(indice);
        xcur=mini.multiplo; tcur=sqrt(cmin.*cmax);
    end
    cfg=[dt a{3} f.i_bms_ol_A f.i_bms_sc_A f.t_bms_ol_s f.t_bms_sc_s a{5} .012 f.fusible_enfriamiento_s];
    if a{2}>=4
        e=f.electronico; Imax=e.limite_A;
        t_e=e.corte_tipico_s; if a{2}==5, t_e=e.corte_sensibilidad_s; end
        cfg(3:6)=[e.nominal_A*1.1, e.limite_A*.999, 3.0, t_e];
    end
    vars={'dt',dt;'evento',evento;'r_nom',13;'r_falla',a{4};'cfg',cfg(:); ...
        'xcur',xcur(:);'tcur',tcur(:);'r_linea',Rf;'param_src',[Vf Imax Rf double(secundario && a{4}<1 && a{2}<4) evento f.hiccup_periodo_s f.hiccup_ventana_s].'};
    for k=1:size(vars,1), assignin(env,vars{k,1},vars{k,2}); end
    set_param(modelo,'StopTime',num2str(tf,16),'Solver','ode23t','MaxStep','dt', ...
        'RelTol','1e-5','AbsTol','1e-7','ReturnWorkspaceOutputs','on');
    fprintf('Caso %s\n',a{1});
    s=sim(modelo);
    t=s.corriente.Time; I=s.corriente.Data(:);
    sb=con_tiempo(s.bms,t,'previous'); sf=con_tiempo(s.fusible,t,'previous');
    se=con_tiempo(s.efuse,t,'previous');
    vv=con_tiempo(s.v_carga,t,'linear'); dd=con_tiempo(s.dosis,t,'previous');
    tb=t(find(sb>.5,1)); tfu=t(find(sf>.5,1)); %#ok<FNDSB>
    ganador='fusible'; apertura=tfu;
    if ~isempty(tb), ganador='BMS'; apertura=tb; end
    te=t(find(se>.5,1)); %#ok<FNDSB>
    if ~isempty(te), ganador='QF3'; apertura=te; end
    if isempty(apertura)
        assert(secundario && a{4}<1,'No se obtuvo apertura en un ensayo requerido.');
        ganador='hiccup sin apertura'; retardo=NaN;
    else
        assert(abs(I(end))<1e-3);
        retardo=apertura-evento;
    end
    ajson=struct('caso',a{1},'inicio_falla_s',evento,'proteccion',ganador, ...
        'retardo_s',retardo,'pico_A',max(abs(I)), ...
        'I2t_A2s',trapz(t(t>=evento),I(t>=evento).^2),'I_residual_A',abs(I(end)), ...
        'corriente_max_convertidor_A',Imax);
    resultados=[resultados ajson]; %#ok<AGROW>
    writetable(table(t,I,vv,sb,sf,dd,se,'VariableNames',{'t_s','I_A','V_carga','BMS','fusible','dosis','QF3'}), ...
        fullfile(dest,[a{1} '.csv']));
    if j==2
        save_system(modelo,fullfile(dest,[modelo '.slx']));
    end
end
assert(all(strcmp({resultados(1:2).proteccion},'BMS')));
assert(all(strcmp({resultados(3:4).proteccion},'fusible')));
assert(all(strcmp({resultados(7:8).proteccion},'QF3')));
writelines(jsonencode(resultados,'PrettyPrint',true),fullfile(dest,'fallos_e02.json'));
disp(struct2table(resultados));
end

function y=con_tiempo(s,t,modo)
[u,n]=unique(s.Time,'last'); a=s.Data(:); y=interp1(u,a(n),t,modo,'extrap');
end
function h=bloque(m,b,n,p,varargin)
h=add_block(b,[m '/' n],'Position',p,'FontName','Times New Roman',varargin{:});
end
function c=chart(m,n,p,programa)
c=bloque(m,'simulink/User-Defined Functions/MATLAB Function',n,p);
q=find(sfroot,'-isa','Stateflow.EMChart','Path',getfullname(c)); q.Script=programa;
end
function cconst(m,b,j,n,var,y)
c=bloque(m,'simulink/Sources/Constant',n,[45 y 158 y+31],'Value',var);
uni(m,c,'Outport',1,b,'Inport',j);
end
function h=conv(m,t,n,u,p)
h=bloque(m,['nesl_utility/' t newline 'Converter'],n,p,'Unit',u);
end
function uni(m,a,ta,ia,b,tb,ib)
pa=get_param(a,'PortHandles'); pb=get_param(b,'PortHandles');
add_line(m,pa.(ta)(ia),pb.(tb)(ib),'autorouting','on');
end
function registrar(m,a,i,n,p)
h=bloque(m,'simulink/Sinks/To Workspace',n,p,'VariableName',n,'SaveFormat','Timeseries');
uni(m,a,'Outport',i,h,'Inport',1);
end
