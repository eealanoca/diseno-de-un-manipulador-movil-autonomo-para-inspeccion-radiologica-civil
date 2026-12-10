function intercambio_brazo_integrado(bloque)
% Intercambio discreto y causal de estados reales y referencias articulares.
bloque.NumDialogPrms=5;
bloque.NumInputPorts=2;
bloque.NumOutputPorts=4;
bloque.InputPort(1).Dimensions=12;
bloque.InputPort(2).Dimensions=6;
for i=1:2
    bloque.InputPort(i).DirectFeedthrough=false;
end
for i=1:3
    bloque.OutputPort(i).Dimensions=6;
end
bloque.OutputPort(4).Dimensions=1;
bloque.SampleTimes=[bloque.DialogPrm(4).Data 0];
bloque.SimStateCompliance='HasNoSimState';
bloque.RegBlockMethod('PostPropagationSetup',@memoria);
bloque.RegBlockMethod('Start',@(b) ejecutar(b,'iniciar'));
bloque.RegBlockMethod('Outputs',@(b) ejecutar(b,'publicar'));
bloque.RegBlockMethod('Update',@(b) ejecutar(b,'actualizar'));
bloque.RegBlockMethod('Terminate',@(b) ejecutar(b,'cerrar'));
end

function memoria(b)
b.NumDworks=2;
b.Dwork(1).Name='mandoAnterior';
b.Dwork(1).Dimensions=21;
b.Dwork(1).DatatypeID=0;
b.Dwork(1).Complexity='Real';
b.Dwork(1).UsedAsDiscState=true;
b.Dwork(2).Name='ultimoPaso';
b.Dwork(2).Dimensions=1;
b.Dwork(2).DatatypeID=0;
b.Dwork(2).Complexity='Real';
b.Dwork(2).UsedAsDiscState=true;
end

function ejecutar(b,operacion)
persistent carpeta robot registro
switch operacion
    case 'iniciar'
        carpeta=string(b.DialogPrm(1).Data);
        robot=importrobot(b.DialogPrm(2).Data,'DataFormat','row');
        robot.Gravity=[0 0 -9.80665];
        assert(abs(getBody(robot,'portacarga').Mass-2)<1e-12, ...
            'El URDF de la planta debe incluir 2 kg en el TCP.');
        inicial=b.DialogPrm(3).Data(:).';
        compensacion=inverseDynamics(robot,inicial,zeros(1,6),zeros(1,6));
        b.Dwork(1).Data=[inicial zeros(1,6) compensacion 0 0 0].';
        b.Dwork(2).Data=0;
        registro=fopen(fullfile(carpeta,'trafico_brazo.csv'),'wt');
        assert(registro>=0,'No se pudo abrir el tráfico articular.');
        fprintf(registro,'%s\n',strjoin(["paso","t_s",compose("q%d_rad",1:6), ...
            compose("qd%d_rad_s",1:6),compose("tau%d_Nm",1:6), ...
            compose("q_activa%d_rad",1:6),compose("qd_activa%d_rad_s",1:6), ...
            compose("q_ref%d_rad",1:6),compose("qd_ref%d_rad_s",1:6), ...
            compose("qdd_ref%d_rad_s2",1:6),"pinza","terminado","proteccion"],","));
        escribir_atomico(fullfile(carpeta,'listo_brazo.txt'),sprintf('Simscape 6R listo.\n'));

    case 'publicar'
        vigente=b.Dwork(1).Data;
        for i=1:3
            b.OutputPort(i).Data=vigente(1+6*(i-1):6*i);
        end
        b.OutputPort(4).Data=double(any(vigente(20:21)));

    case 'actualizar'
        vigente=b.Dwork(1).Data;
        if any(vigente(20:21))
            return
        end
        k=b.Dwork(2).Data+1;
        t=b.CurrentTime;
        estado=b.InputPort(1).Data(:);
        par=b.InputPort(2).Data(:);
        assert(all(isfinite([estado;par])),'Estado o pares articulares no finitos.');
        escribir_atomico(fullfile(carpeta,'estado_brazo.csv'),fila_csv([k;t;estado]));
        plazo=30;
        if k==1
            plazo=b.DialogPrm(5).Data;
        end
        ref=leer_referencia(carpeta,k,t,plazo);
        q=ref(3:8).'; qd=ref(9:14).'; qdd=ref(15:20).';
        if ref(23)
            q=estado(1:6).';
            qd=zeros(1,6);
            qdd=zeros(1,6);
        end
        compensacion=inverseDynamics(robot,q,qd,qdd);
        fprintf(registro,'%s',fila_csv([k;t;estado;par;vigente(1:12);q(:);qd(:);qdd(:);ref(21:23)]));
        b.Dwork(1).Data=[q qd compensacion ref(21:23).'].';
        b.Dwork(2).Data=k;

    case 'cerrar'
        if ~isempty(registro) && registro>=0
            fclose(registro);
        end
        clear carpeta robot registro
end
end

function referencia=leer_referencia(carpeta,paso,tiempo,plazo)
archivo=fullfile(carpeta,'referencia_brazo.csv');
reloj=tic;
while toc(reloj)<plazo
    if isfile(archivo)
        referencia=str2double(split(strip(string(fileread(archivo))),","));
        assert(numel(referencia)==23 && all(isfinite(referencia)), ...
            'AETHER:TramaArticular','Se espera una referencia de 23 valores finitos.');
        assert(ismember(referencia(1),[paso-1 paso]), ...
            'AETHER:PasoArticular','Respuesta duplicada, perdida o fuera de orden.');
        if referencia(1)==paso
            assert(abs(referencia(2)-tiempo)<1e-8 && all(ismember(referencia(21:23),[0 1])), ...
                'AETHER:SelloArticular','Sello o indicadores inválidos en la referencia.');
            return
        end
    end
    pause(.004);
end
error('AETHER:ReferenciaArticularAgotada','Sin referencia para el ciclo %d de Simscape.',paso);
end

function fila=fila_csv(datos)
fila=[char(strjoin(compose('%.17g',datos(:)).',',')) newline];
end

function escribir_atomico(archivo,contenido)
temporal=archivo+".tmp";
f=fopen(temporal,'wt');
assert(f>=0,'No se pudo abrir el mensaje temporal de Simscape.');
fprintf(f,'%s',contenido);
assert(fclose(f)==0,'No se pudo cerrar el mensaje temporal de Simscape.');
origen=java.io.File(char(temporal));
destino=java.io.File(char(archivo));
opciones=javaArray('java.nio.file.CopyOption',2);
opciones(1)=java.nio.file.StandardCopyOption.ATOMIC_MOVE;
opciones(2)=java.nio.file.StandardCopyOption.REPLACE_EXISTING;
java.nio.file.Files.move(origen.toPath(),destino.toPath(),opciones);
end
