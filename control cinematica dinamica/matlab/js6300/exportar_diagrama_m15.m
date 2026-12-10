function exportar_diagrama_m15(modelo, carpeta)
% Reordena una copia en memoria del modelo ejecutado M14 y exporta su esquema.
load_system(modelo);
[~,m]=fileparts(modelo);
fin=onCleanup(@() close_system(m,0));
dirs = {
 'Recepción y publicación ROS 2', [45 152 232 249];
 'Percepción RGB', [326 297 475 358];
 'Supervisor y control', [578 135 770 279];
 'Ruta JS6300', [357 37 455 65];
 'Horizonte y llegada', [346 90 466 116];
 'Registro', [836 161 952 191];
 'Confirmar envío', [811 248 912 279];
 'Fin de misión', [965 248 1047 279]};
for i=1:size(dirs,1)
    set_param([m '/' dirs{i,1}], 'Position', dirs{i,2}, 'FontName','Times New Roman','FontSize','12');
end
conexiones={
'Recepción y publicación ROS 2/1','Supervisor y control/1','Pose y LiDAR';
'Recepción y publicación ROS 2/2','Percepción RGB/1','RGB8';
'Percepción RGB/1','Supervisor y control/2','Rumbo y detección';
'Ruta JS6300/1','Supervisor y control/3','';
'Horizonte y llegada/1','Supervisor y control/4','';
'Supervisor y control/1','Registro/1','';
'Supervisor y control/1','Recepción y publicación ROS 2/1','';
'Supervisor y control/2','Confirmar envío/1','';
'Confirmar envío/1','Fin de misión/1',''};
for i=size(conexiones,1):-1:1
    delete_line(m,conexiones{i,1},conexiones{i,2});
end
for i=1:size(conexiones,1)
    if ismember(i,[4 5 7]), continue; end
    h=add_line(m,conexiones{i,1},conexiones{i,2},'autorouting','on');
    if ~isempty(conexiones{i,3}), set_param(h,'Name',conexiones{i,3}); end
end
pc=get_param([m '/Supervisor y control'],'PortHandles');
pr=get_param([m '/Recepción y publicación ROS 2'],'PortHandles');
p0=get_param(pc.Outport(1),'Position');
p1=get_param(pr.Inport(1),'Position');
% La realimentación sale de la rama común y vuelve por el margen inferior.
add_line(m,[796 p0(2);796 426;20 426;20 p1(2);p1]);
for i=4:5
    partes=strsplit(conexiones{i,1},'/');
    puertos=get_param([m '/' partes{1}],'PortHandles');
    inicio=get_param(puertos.Outport(1),'Position');
    destino=get_param(pc.Inport(i-1),'Position');
    x=535 + 18*(5-i);
    add_line(m,[inicio;x inicio(2);x destino(2);destino]);
    assert(get_param(get_param(pc.Inport(i-1),'Line'),'SrcPortHandle')==puertos.Outport(1));
end
assert(get_param(get_param(pr.Inport(1),'Line'),'SrcPortHandle')==pc.Outport(1));
anns=find_system(m,'SearchDepth',1,'FindAll','on','Type','annotation');
for k=1:numel(anns)
    a=get_param(anns(k),'Object');
    a.Position=[45 17 358 38];
    a.FontSize=12;
    a.FontName='Times New Roman';
end
nota=Simulink.Annotation(m,'Consigna recibida por Gazebo en el paso sincronizado');
nota.Position=[295 432 701 451];
nota.FontName='Times New Roman'; nota.FontSize=12;

if ~isfolder(carpeta), mkdir(carpeta); end
print(['-s' m],'-dpng','-r200',fullfile(carpeta,'simulink_navegacion.png'));
for k=size(dirs,1):-1:1
    bloques(k)=struct('nombre',dirs{k,1}, ...
        'tipo',get_param([m '/' dirs{k,1}],'BlockType'));
end
for k=size(conexiones,1):-1:1
    arcos(k)=struct('origen',conexiones{k,1},'destino',conexiones{k,2});
end
manifest=struct('modelo',m,'paso_s',str2double(get_param(m,'FixedStep')), ...
    'solucionador',get_param(m,'Solver'),'bloques',bloques,'conexiones',arcos);
f=fopen(fullfile(carpeta,'simulink_navegacion.json'),'w','n','UTF-8');
fprintf(f,'%s\n',jsonencode(manifest,PrettyPrint=true)); fclose(f);
end
