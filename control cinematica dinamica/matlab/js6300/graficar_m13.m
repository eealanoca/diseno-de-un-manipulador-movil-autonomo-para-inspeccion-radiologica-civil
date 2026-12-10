function graficar_m13(out,renderModelo)
if nargin<2, renderModelo=true; end
% Traza nativa del lazo y edades de las observaciones.
T = readtable(fullfile(out, 'lazo_gazebo.csv'));
c = [0.12 .31 .44];
a = [0.73 .31 .13];
f = figure('Visible','off','Color','w','Units','centimeters','Position',[1 1 15.4 11.4]);
q = tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
t = T.t_s;
ax(1)=nexttile(q);
plot(t,T.v_m_s,'LineWidth',1.3,'Color',c);
ylabel('v [m/s]'); ylim([-.025 .52]);
title('Velocidad transmitida');
ax(2)=nexttile(q);
plot(t,T.w_rad_s,'LineWidth',1.3,'Color',c);
ylabel('omega [rad/s]'); ylim([-.77 .77]);
title('Consigna de guiñada');
ax(3)=nexttile(q);
plot(t,T.frente_m,'Color',c,'LineWidth',1.2); hold on
yline(.43,'--','0,43 m','Color',a,'LabelVerticalAlignment','middle');
r = T.rango_bastidor_m;
r(r>=4)=NaN;
plot(t,r,'Color',a,'LineWidth',2);
ylabel('Rango [m]'); ylim([0 4.25]);
xlabel('Tiempo de Gazebo [s]');
title('LiDAR nativo');
ax(4)=nexttile(q);
plot(t,T.px_marcador,'Color',c,'LineWidth',1.3); hold on
if any(T.fase==4)
    n = find(T.fase==4,1);
    xline(t(n),'--','Confirmación','Color',a);
end
ylabel('Píxeles segmentados');
xlabel('Tiempo de Gazebo [s]');
title('Tarjeta bicolor en cámara');
linkaxes(ax,'x');
xlim(ax(1),[0 max(t)+1]);
for k=1:numel(ax)
    grid(ax(k),'on');
    tinta = [.12 .19 .25];
    set(ax(k),'Box','off','FontName','Times New Roman','FontSize',11, ...
        'Color','white','XColor',tinta,'YColor',tinta,'GridColor',tinta,'GridAlpha',.15);
    for label=[ax(k).Title,ax(k).XLabel,ax(k).YLabel]
        set(label,'Color',tinta,'FontSize',11);
    end
end
exportgraphics(f,fullfile(out,'senales_lazo_cerrado.pdf'),'ContentType','vector','Width',15.4,'Units','centimeters');
close(f)
if isfile(fullfile(out,'contacto_orugas.csv')), graficar_contacto_m14(out); end
if ~renderModelo, return; end
mdl = 'aether_js6300_lazo_cerrado';
load_system(fullfile(out,[mdl '.slx']));
try
    bloques = find_system(mdl,'SearchDepth',1,'Type','Block');
    for k=1:numel(bloques)
        set_param(bloques{k},'FontName','Times New Roman','FontSize','12');
    end
    save_system(mdl);
    print(['-s' mdl],'-dpng','-r200',fullfile(out,'modelo_simulink.png'));
catch ex
    warning('%s',ex.message);
end
close_system(mdl,0);
end
