function exportar_simulink(raiz)
% Exporta dos vistas nativas del modelo E02 ya verificado.
origen=fullfile(raiz,'control cinematica dinamica','estudios','fase9_e02');
destino=fullfile(raiz,'control cinematica dinamica','estudios','manipulacion_m15');
titulo='aether_coordinado_e02';
load_system(fullfile(origen,[titulo '.slx']));
cerrar=onCleanup(@() close_system(titulo,0)); %#ok<NASGU>
set_param(titulo,'ScreenColor','white');
% Los rótulos se sitúan sobre las ramas de retorno.
modos=[titulo '/Modos y traccion diferencial'];
planta=[titulo '/Planta movil URDF'];
set_param(planta,'ContentPreviewEnabled','off');
rotular(titulo,modos,'Modos y tracción diferencial');
rotular(titulo,planta,'Planta móvil URDF');
print(['-s' titulo],'-dpng','-r200',fullfile(destino,'simulink_ensayo_e02.png'));
control=[titulo '/Control de seis juntas'];
set_param(control,'ScreenColor','white');
print(['-s' control],'-dpng','-r200',fullfile(destino,'simulink_control_juntas_e02.png'));
end


function rotular(modelo,bloque,nombre)
set_param(bloque,'ShowName','off');
limite=get_param(bloque,'Position');
rotulo=Simulink.Annotation(modelo,nombre);
rotulo.FontName='Times New Roman';
rotulo.FontSize=10;
rotulo.FontWeight='bold';
rotulo.HorizontalAlignment='center';
rotulo.BackgroundColor='automatic';
rotulo.FixedWidth='on';
rotulo.FixedHeight='on';
rotulo.Position=[limite(1)+3 limite(2)-32 limite(3)-3 limite(2)-14];
end
