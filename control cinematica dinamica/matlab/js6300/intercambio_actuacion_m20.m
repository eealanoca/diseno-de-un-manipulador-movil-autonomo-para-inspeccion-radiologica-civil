function intercambio_actuacion_m20(b)
% Espera una solicitud por paso y devuelve la salida real de Simulink.
b.NumDialogPrms = 2;
b.NumInputPorts = 1;
b.NumOutputPorts = 4;
b.InputPort(1).Dimensions = 2;
b.InputPort(1).DirectFeedthrough = false;
b.OutputPort(1).Dimensions = 2;
b.OutputPort(2).Dimensions = 2;
b.OutputPort(3).Dimensions = 1;
b.OutputPort(4).Dimensions = 1;
b.SampleTimes = [b.DialogPrm(2).Data 0];
b.SimStateCompliance = 'HasNoSimState';
b.RegBlockMethod('Start',@(x) intercambio('iniciar',x));
b.RegBlockMethod('Outputs',@(x) intercambio('leer',x));
b.RegBlockMethod('Update',@(x) intercambio('responder',x));
b.RegBlockMethod('Terminate',@(x) intercambio('cerrar',x));
end

function intercambio(operacion,b)
persistent carpeta solicitud pendiente ultimoPaso ultimoTiempo logId
switch operacion
    case 'iniciar'
        carpeta = b.DialogPrm(1).Data;
        solicitud = zeros(8,1);
        pendiente = false;
        ultimoPaso = 0;
        ultimoTiempo = -inf;
        logId = fopen(fullfile(carpeta,'actuacion_simulink.csv'),'wt');
        assert(logId >= 0,'No se pudo abrir el registro de actuación Simulink.');
        fprintf(logId,['paso,t_s,v_solicitada_m_s,w_solicitada_rad_s,' ...
            'v_limite_m_s,w_limite_rad_s,permiso,fin,v_aplicada_m_s,w_aplicada_rad_s\n']);
        escribir_atomico(fullfile(carpeta,'listo.txt'),'Simulink M20 listo.\n');
    case 'leer'
        if ~pendiente && ~solicitud(8)
            timeout = 4 + 56*(ultimoPaso == 0);
            solicitud = esperar_solicitud(carpeta,ultimoPaso,ultimoTiempo,timeout);
            pendiente = true;
        end
        b.OutputPort(1).Data = solicitud(3:4);
        b.OutputPort(2).Data = solicitud(5:6);
        b.OutputPort(3).Data = solicitud(7);
        b.OutputPort(4).Data = solicitud(8);
    case 'responder'
        if pendiente
            u = b.InputPort(1).Data(:);
            assert(all(isfinite(u)) && all(abs(u) <= solicitud(5:6) + 1e-12), ...
                'Consigna fuera de los límites de actuación.');
            assert((solicitud(7) && ~solicitud(8)) || all(u == 0), ...
                'La actuación debe permanecer inhibida durante el paro.');
            respuesta = [solicitud(1:2);u];
            escribir_atomico(fullfile(carpeta,'respuesta.csv'), ...
                sprintf('%d,%.17g,%.17g,%.17g\n',respuesta));
            fprintf(logId,'%d,%.17g,%.17g,%.17g,%.17g,%.17g,%d,%d,%.17g,%.17g\n', ...
                [solicitud;u]);
            ultimoPaso = solicitud(1);
            ultimoTiempo = solicitud(2);
            pendiente = false;
        end
    case 'cerrar'
        if ~isempty(logId) && logId >= 0
            fclose(logId);
        end
        clear carpeta solicitud pendiente ultimoPaso ultimoTiempo logId
end
end

function datos = esperar_solicitud(carpeta,ultimoPaso,ultimoTiempo,timeout)
entrante = fullfile(carpeta,'solicitud.csv');
espera = tic;
while toc(espera) < timeout
    if isfile(entrante)
        datos = str2double(split(strip(string(fileread(entrante))),','));
        assert(numel(datos)==8 && all(isfinite(datos)), ...
            'Se esperaba una solicitud de ocho valores finitos.');
        assert(datos(1)==ultimoPaso || datos(1)==ultimoPaso+1, ...
            'Paso perdido o desordenado en el intercambio con ROS 2.');
        if datos(1)==ultimoPaso+1
            assert(datos(2)>ultimoTiempo && datos(2)>=0 && all(datos(5:6)>=0) ...
                && all(ismember(datos(7:8),[0 1])), ...
                'Sello, límites o permisos inválidos en la solicitud.');
            return
        end
    end
    pause(.004);
end
error('AETHER:M20:SinSolicitud','No llegó la solicitud ROS 2 para el paso %d.',ultimoPaso+1);
end

function escribir_atomico(destino,contenido)
temporal = destino + ".tmp";
salida = fopen(temporal,'wt');
assert(salida>=0,'No se pudo crear el mensaje temporal de Simulink.');
fprintf(salida,'%s',contenido);
assert(fclose(salida)==0,'No se pudo cerrar el mensaje temporal de Simulink.');
origen = javaObject('java.io.File',char(temporal));
archivo = javaObject('java.io.File',char(destino));
opciones = javaArray('java.nio.file.CopyOption',1);
opciones(1) = javaMethod('valueOf','java.nio.file.StandardCopyOption','ATOMIC_MOVE');
javaMethod('move','java.nio.file.Files',origen.toPath(),archivo.toPath(),opciones);
end
