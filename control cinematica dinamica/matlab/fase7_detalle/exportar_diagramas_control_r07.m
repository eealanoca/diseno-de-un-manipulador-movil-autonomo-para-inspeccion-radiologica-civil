function exportar_diagramas_control_r07(salida)
% Guarda vistas nativas, sin miniaturas superpuestas al nombre de señales.
salida=char(java.io.File(salida).getCanonicalPath());
anterior=pwd;
cd(fullfile(salida,'urdf'));
volver=onCleanup(@() cd(anterior)); %#ok<NASGU>
modelo='aether_control_r07';
cargado=bdIsLoaded(modelo);
if ~cargado
    load_system([modelo '.slx']);
    cerrar=onCleanup(@() close_system(modelo,0)); %#ok<NASGU>
end
sub={ [modelo '/Referencia DH'],[modelo '/Control articular por par'],[modelo '/Planta URDF R07'] };
colores={'[0.88,0.94,0.96]','[0.97,0.94,0.84]','[0.90,0.95,0.90]'};
rotulos={'alternate','normal','normal'};
for i=1:numel(sub)
    set_param(sub{i},'BackgroundColor',colores{i},'NamePlacement',rotulos{i}, ...
        'Mask','on','MaskIconOpaque','opaque-with-ports','MaskDisplay','disp('' '')');
end
set_param([modelo '/Par externo J2'],'NamePlacement','alternate');
set_param([modelo '/par_motor'],'Position',[540 17 627 42],'NamePlacement','alternate');
sistemas={modelo,sub{2},sub{1}};
archivos={'simulink_control_r07','simulink_pd_r07','simulink_referencia_r07'};
for i=1:numel(sistemas)
    bloques=find_system(sistemas{i},'SearchDepth',1,'LookUnderMasks','all','Type','Block');
    for j=1:numel(bloques)
        set_param(bloques{j},'FontName','Times New Roman');
    end
    set_param(sistemas{i},'ZoomFactor','FitSystem');
    print(['-s' sistemas{i}],'-dpng','-r220',fullfile(salida,[archivos{i} '.png']));
end
save_system(modelo);
end
