function informe = importar_urdf_r06(directorio, serie)
% Importa el mismo URDF a Robotics System Toolbox y Simscape Multibody.
if nargin<2, serie='R06'; end
sufijo=lower(char(serie));
if nargin==0
    raiz = fileparts(mfilename('fullpath'));
    while ~isfile(fullfile(raiz, 'environment.yml'))
        padre = fileparts(raiz);
        assert(~strcmp(raiz, padre), 'No se encontró la raíz del proyecto AETHER.');
        raiz = padre;
    end
    directorio = fullfile(raiz,'build','seguridad_r06','urdf');
end
[ok, datosPath] = fileattrib(directorio);
assert(ok && datosPath.directory,'Indica la carpeta que contiene el URDF y meshes.');
directorio = datosPath.Name;
anterior = pwd;
cd(directorio);
volver = onCleanup(@() cd(anterior)); %#ok<NASGU>
urdf = ['aether_' sufijo '.urdf'];
param = jsondecode(fileread(['urdf_parametros_' sufijo '.json']));
robot = importrobot(urdf,'DataFormat','row','MeshPath',directorio);
robot.Gravity=[0 0 -9.80665];
q = param.estiba_rad(:).';
assert(numel(homeConfiguration(robot))==6);
partes = [robot.Bodies{:}];
assert(abs(sum([partes.Mass])-param.masa_kg)<1e-8);
datos = jsondecode(fileread(fullfile(directorio,'..',['propiedades_' sufijo '.json'])));
estiba = jsondecode(fileread(fullfile(directorio,'..',['estiba_' sufijo '.json'])));
comprobaciones = [q; deg2rad(estiba.preparacion_deg(:).'); ...
                  deg2rad([17 79 -91 22 -54 31])];
tabla = jsondecode(fileread(fullfile(directorio,'..',['tabla_dh_' sufijo '.json'])));
errorTCP = zeros(1,size(comprobaciones,1));
for i=1:size(comprobaciones,1)
    Q=comprobaciones(i,:);
    transformada = getTransform(robot,Q,'tool0','base_link');
    T=directa_dh(tabla,Q);
    errorTCP(i)=norm(transformada(1:3,4)-T(1:3,4));
end
assert(max(errorTCP)<1e-8,'El TCP de importrobot difiere del cálculo DH.');
assert(all(eig(massMatrix(robot,q))>0),'Inercia articular fuera de rango.');
nombre=['aether_urdf_' sufijo];
if bdIsLoaded(nombre), close_system(nombre,0); end
smimport(urdf,'ModelName',nombre);
modelo=nombre;
bloques = find_system(modelo,'LookUnderMasks','all','FollowLinks','on','Type','Block');
juntas = {};
solidos=0;
for i=1:numel(bloques)
    b=bloques{i};
    referencia=get_param(b,'ReferenceBlock');
    tipo=get_param(b,'MaskType');
    if endsWith(referencia,'/Revolute Joint') || strcmp(tipo,'Revolute Joint')
        juntas{end+1}=b; %#ok<AGROW>
    end
    if endsWith(referencia,'File Solid') || strcmp(tipo,'File Solid'), solidos=solidos+1; end
end
assert(numel(juntas)==6,'Se requieren seis bloques de junta revoluta.');
assert(solidos>6,'Faltan geometrías visuales importadas al modelo.');
for i=1:numel(juntas)
    b=juntas{i};
    id=regexp(get_param(b,'Name'),'j([1-6])','tokens','once');
    assert(~isempty(id),'El nombre de junta importada difiere del URDF.');
    pos=q(str2double(id{1}));
    set_param(b,'PositionTargetSpecify','on','PositionTargetValue',num2str(pos,17), ...
        'PositionTargetValueUnits','rad');
end
save_system(modelo,fullfile(directorio,[nombre '.slx']));
set_param(modelo,'SimulationCommand','update');
informe=struct('modelo',[nombre '.slx'],'version_matlab',version,'sha256_cad',param.sha256_cad, ...
    'juntas_revolutas',numel(juntas),'solidos_visuales',solidos,'masa_kg',sum([partes.Mass]), ...
    'posturas_cotejadas_DH',size(comprobaciones,1),'error_maximo_TCP_m',max(errorTCP), ...
    'estiba_rad',q,'tcp_estiba_m',reshape(getTransform(robot,q,'tool0','base_link')*[0;0;0;1],1,[]), ...
    'radio_oruga_m',datos.ejes_oruga.radio_m);
if strcmp(sufijo,'r07')
    trayectoria=readtable(fullfile(directorio,'..',['trayectoria_' sufijo '.csv']));
    q_muestras=trayectoria{:,compose('q%d_rad',1:6)};
    qd_muestras=trayectoria{:,compose('qd%d_rad_s',1:6)};
    qdd_muestras=trayectoria{:,compose('qdd%d_rad_s2',1:6)};
    par_ref=trayectoria{:,compose('tau%d_Nm',1:6)};
    par=zeros(size(par_ref));
    for i=1:height(trayectoria)
        par(i,:)=inverseDynamics(robot,q_muestras(i,:),qd_muestras(i,:),qdd_muestras(i,:));
    end
    diferencia=max(abs(par-par_ref),[],'all');
    assert(diferencia<1e-7,'La dinámica inversa del URDF difiere del balance Newton–Euler.');
    informe.comprobacion_dinamica_inversa=struct('muestras',height(trayectoria), ...
        'error_max_Nm',diferencia,'pares_pico_Nm',max(abs(par),[],1));
end
f=fopen(['verificacion_urdf_' sufijo '.json'],'w');
assert(f>=0);
fprintf(f,'%s\n',jsonencode(informe,PrettyPrint=true));
fclose(f);
disp(informe);
end

function T=directa_dh(d,q)
T=d.base;
for i=1:6
    a=d.a_m(i); z=d.d_m(i); t=q(i)+d.theta_offset_rad(i);
    ct=cos(t); st=sin(t); ca=cos(d.alpha_rad(i)); sa=sin(d.alpha_rad(i));
    T=T*[ct -st*ca st*sa a*ct; st ct*ca -ct*sa a*st; 0 sa ca z; 0 0 0 1];
end
T=T*d.herramienta;
end
