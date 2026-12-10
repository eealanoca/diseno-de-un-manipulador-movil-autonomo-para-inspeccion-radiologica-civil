function info=simular_navegacion_e02()
local=fileparts(mfilename('fullpath'));
control=fileparts(fileparts(local));
src=fullfile(control,'software','e02','src');
dest=fullfile(control,'estudios','fase9_e02');
if ~isfolder(dest), mkdir(dest); end
mex('-silent','-outdir',dest,'-output','aether_nav_mex', ...
    fullfile(src,'aether_nav_mex.c'),fullfile(src,'aether_nav.c'));
addpath(dest);
m='aether_navegacion_e02';
if bdIsLoaded(m), close_system(m,0); end
load_system('simulink'); new_system(m);
fin=onCleanup(@() close_system(m,0)); %#ok<NASGU>
dt=b(m,'simulink/Sources/Digital Clock','Cadencia de navegacion',[37 42 154 70],'SampleTime','.02');
p=b(m,'simulink/Discrete/Unit Delay','Estado de la planta',[708 41 803 80], ...
    'SampleTime','.02','InitialCondition','zeros(5,1)');
s=b(m,'simulink/Discrete/Unit Delay','Estado del estimador',[543 255 635 297], ...
    'SampleTime','.02','InitialCondition','[zeros(5,1);1;0;0]');
esc=f(m,'LiDAR RGBD IMU y encoders',[226 44 365 182],fileread(fullfile(local,'escena_nav_e02.m')));
reg=f(m,'Control de navegacion C SIL',[448 106 605 210],sprintf([ ...
    'function [y,x]=paso(s,u)\n' ...
    'coder.extrinsic(''aether_nav_mex'');\n' ...
    'y=zeros(10,1);\ny=aether_nav_mex(s,u);\nx=y(1:8);\nend\n']));
mod=f(m,'Integracion diferencial',[688 128 808 227],fileread(fullfile(local,'planta_nav_e02.m')));
caso=b(m,'simulink/Sources/Constant','Escenario',[45 147 118 173],'Value','escenario');
link(m,p,1,esc,1); link(m,dt,1,esc,2); link(m,caso,1,esc,3);
link(m,s,1,reg,1); link(m,esc,1,reg,2); link(m,reg,2,s,1);
link(m,p,1,mod,1); link(m,reg,1,mod,2); link(m,mod,1,p,1);
registrar(m,p,'pose',[898 42 986 65]);
registrar(m,esc,'sensado',[390 26 484 48]);
registrar(m,reg,'control',[907 135 986 160]);
env=get_param(m,'ModelWorkspace');
set_param(m,'Solver','FixedStepDiscrete','FixedStep','.02','StopTime','17', ...
    'ReturnWorkspaceOutputs','on');
info=struct([]);
for j=1:2
    assignin(env,'escenario',j);
    s0=sim(m);
    t=s0.control.Time;
    pose=dato(s0.pose); y=dato(s0.control); u=dato(s0.sensado);
    modo=round(y(:,9)); metas=[2,.16];
    assert(all(abs(y(modo~=0,4))<1e-10));
    assert(norm(pose(end,1:2)-metas)<.06);
    if j==1
        assert(any(modo==3 & t>=2 & t<4.1) && any(modo==3 & t>=5.2 & t<6.1));
    else
        assert(any(modo==2) && any(modo==4) && all(modo(t>=8.25 & t<9.29)==1));
    end
    info=[info struct('caso',j,'error_final_m',norm(pose(end,1:2)-metas), ...
        'error_odom_pico_m',max(vecnorm(pose(:,1:2)-y(:,1:2),2,2)), ...
        'v_max_m_s',max(pose(:,4)),'muestras_obstaculo',nnz(modo==3), ...
        'muestras_dato_vencido',nnz(modo==2),'muestras_enclavado',nnz(modo==1))]; %#ok<AGROW>
    d=[t pose y u(:,5:6) u(:,7:10)];
    nombres={'t_s','x_m','y_m','psi_rad','v_m_s','w_rad_s','x_odom_m','y_odom_m','psi_odom_rad', ...
        'v_cmd_m_s','w_cmd_rad_s','latch','v_odom_m_s','w_odom_rad_s','modo','distancia_guardia_m', ...
        'lidar_m','camara_m','edad_lidar_s','edad_camara_s','edad_imu_s','edad_orugas_s'};
    writetable(array2table(d,'VariableNames',nombres),fullfile(dest,sprintf('navegacion_%d.csv',j)));
end
assignin(env,'escenario',1);
save_system(m,fullfile(dest,[m '.slx']));
writelines(jsonencode(info,'PrettyPrint',true),fullfile(dest,'navegacion_e02.json'));
disp(struct2table(info));
end
function y=dato(t)
y=squeeze(t.Data);
if size(y,1)~=numel(t.Time), y=y.'; end
end
function h=b(m,t,n,p,varargin)
h=add_block(t,[m '/' n],'Position',p,'FontName','Times New Roman',varargin{:});
end
function h=f(m,n,p,s)
h=b(m,'simulink/User-Defined Functions/MATLAB Function',n,p);
chart=find(sfroot,'-isa','Stateflow.EMChart','Path',getfullname(h));
chart.Script=s;
end
function link(m,a,i,b,j)
p=get_param(a,'PortHandles'); q=get_param(b,'PortHandles');
add_line(m,p.Outport(i),q.Inport(j),'autorouting','on');
end
function registrar(m,h,n,p)
r=b(m,'simulink/Sinks/To Workspace',n,p,'VariableName',n,'SaveFormat','Timeseries');
link(m,h,1,r,1);
end
