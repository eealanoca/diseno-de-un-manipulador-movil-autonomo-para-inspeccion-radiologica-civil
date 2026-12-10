function graficar_contacto_m14(out, destino)
if nargin<2, destino=out; end
% Curvas medidas en Gazebo para la planta con dos huellas.
D=readtable(fullfile(out,'contacto_orugas.csv'));
S=jsondecode(fileread(fullfile(out,'parametros.json')));
t=D.t_s;
ink=[.12 .19 .25]; blue=[.12 .38 .54]; ochre=[.74 .34 .13];
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1 1 15.4 11.4]);
q=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
ax(1)=nexttile(q);
plot(t,1000*(D.z_m-D.z_m(1)),'Color',blue,'LineWidth',1.4);
yline(0,':','Color',ink);
title('Altura de la base'); ylabel('Cambio en z [mm]');
ax(2)=nexttile(q);
plot(t,D.normal_i_N,'Color',blue,'LineWidth',1.25); hold on
plot(t,D.normal_d_N,'Color',ochre,'LineWidth',1.25);
yline(S.masa_compuesta_kg*9.80665/2,':','Color',ink);
title('Carga normal por oruga'); ylabel('Reacción [N]');
lg=legend('Izquierda','Derecha','Peso/2','Location','northoutside','Orientation','horizontal','Box','off');
set(lg,'FontName','Times New Roman','FontSize',11,'TextColor',ink,'Color','w');
ax(3)=nexttile(q);
plot(t,D.v_ref_m_s,'--','Color',ochre,'LineWidth',1.1); hold on
plot(t,D.v_medida_m_s,'Color',blue,'LineWidth',1.25);
title('Avance de la base'); ylabel('Velocidad [m/s]');
xlabel('Tiempo [s]');
lg=legend('Referencia','Gazebo','Location','northoutside','Orientation','horizontal','Box','off');
set(lg,'FontName','Times New Roman','FontSize',11,'TextColor',ink,'Color','w');
ax(4)=nexttile(q);
plot(t,D.w_ref_rad_s,'--','Color',ochre,'LineWidth',1.1); hold on
plot(t,D.w_medida_rad_s,'Color',blue,'LineWidth',1.25);
title('Guiñada de la base'); ylabel('Velocidad [rad/s]');
xlabel('Tiempo [s]');
linkaxes(ax,'x'); xlim(ax(1),[0 t(end)]);
for k=1:numel(ax)
    grid(ax(k),'on');
    set(ax(k),'Box','off','FontName','Times New Roman','FontSize',11, ...
        'Color','white','XColor',ink,'YColor',ink,'GridColor',ink,'GridAlpha',.16);
    for label=[ax(k).Title,ax(k).XLabel,ax(k).YLabel]
        set(label,'Color',ink,'FontSize',11);
    end
end
exportgraphics(f,fullfile(destino,'contacto_orugas.pdf'), ...
    'ContentType','vector','Width',15.4,'Units','centimeters');
close(f);
end
