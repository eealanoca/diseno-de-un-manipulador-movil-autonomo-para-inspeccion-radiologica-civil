function exportar_esquema_brazo(modelo, archivo)
% Exporta el modelo nativo con rótulos situados fuera de las líneas de señal.
modelo = char(modelo);
rotulos = {
    'Intercambio con planificador en linea', 'Intercambio con el planificador', [164 82], '[0.85 0.92 0.96]'
    'PD y compensacion dinamica', 'PD y dinámica inversa', [440 82], '[0.96 0.92 0.80]'
    'Simscape Multibody URDF 6R', 'Simscape Multibody · URDF 6R', [660 82], '[0.85 0.93 0.89]'
    'Sensores articulares', 'Estado articular', [915 82], 'black'
};
for k=1:size(rotulos,1)
    bloque = [modelo '/' rotulos{k,1}];
    set_param(bloque,'ShowName','off','BackgroundColor',rotulos{k,4});
    disponibles = get_param(bloque,'ObjectParameters');
    if isfield(disponibles,'ContentPreviewEnabled')
        set_param(bloque,'ContentPreviewEnabled','off');
    end
    rotulo = Simulink.Annotation(modelo,rotulos{k,2});
    rotulo.Position = rotulos{k,3};
    rotulo.FontName = 'Times New Roman';
    rotulo.FontSize = 11;
    rotulo.FontWeight = 'bold';
end
print(['-s' modelo],'-dpng','-r180',char(archivo));
end
