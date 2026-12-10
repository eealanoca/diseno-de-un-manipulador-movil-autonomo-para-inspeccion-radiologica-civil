function [utilizacion, indices, nombres] = verificar_retencion_r07(F,M,interfaz,solape)
% F y M se expresan en el TCP, en N y N·m. La salida es demanda/admisible.
% Para guías, casquillos, cartuchos y mordaza se considera toda la reacción
% aplicada a un lado. Se ensayan ambos signos del desplazamiento transversal.
    p=interfaz.verificacion_direccional;
    M=1000*M;
    indices=zeros(size(F,1),6);
    nombres={'guia','apoyo_guia','casquillo','raiz_mordaza','llave','cajera'};
    d=p.guia_d_mm; S=pi*d^2/4; Z=pi*d^3/32;
    a=p.apoyo_guia_interior_mm; b=p.apoyo_guia_exterior_mm;
    y=p.semiluz_mordaza_mm; C=p.ancho_casquillo_mm;
    largoCarga=p.brazo_carga_casquillo_mm;
    alturaLlave=p.alto_llave_mm; largoLlave=p.largo_llave_mm;
    e=p.profundidad_apoyo_llave_mm;
    if nargin==4
        % El solape ya descuenta chaflán, tolerancias y juego del seguro.
        % Se resta una reserva adicional de desgaste para el área portante.
        e=max(1e-6,solape-p.reserva_desgaste_mm);
    end
    K=p.factor_entalla_mordaza;
    limites=[interfaz.guia_fluencia_MPa,p.fluencia_apoyo_guia_MPa, ...
             p.fluencia_casquillo_MPa,p.fluencia_mordaza_MPa, ...
             p.fluencia_mordaza_MPa,p.fluencia_cajera_MPa];

    for s=[-1,1]
        Mg=M-cross(repmat([p.x_guia_relativo_tcp_mm,s*y,0],size(F,1),1),F,2);
        for g=[-1,1]
            frx=F(:,1)/2+g*Mg(:,2)/(2*p.z_guia_mm);
            frz=F(:,3)/2;
            fuerza=[frx,frz];
            % Los dos extremos de la carga del casquillo aplican la fuerza
            % radial y los pares alrededor de X y Z en cada guía.
            parEnGuia=Mg(:,[3,1]).*[1,-1]/2;
            f1=fuerza/2+s*parEnGuia/largoCarga;
            f2=fuerza/2-s*parEnGuia/largoCarga;
            u1=y-largoCarga/2; u2=y+largoCarga/2;
            Rint=-((b-u1)*f1+(b-u2)*f2)/(b-a);
            Rext=-fuerza-Rint;
            B1=Rint*(u1-a);
            B2=Rint*(u2-a)+f1*(u2-u1);
            Bmax=max(vecnorm(B1,2,2),vecnorm(B2,2,2));
            Vmax=max([vecnorm(Rint,2,2),vecnorm(Rint+f1,2,2),vecnorm(Rext,2,2)],[],2);
            sigmaGuia=hypot(Bmax/Z,sqrt(3)*4*Vmax/(3*S));
            presionApoyo=max(vecnorm(Rint,2,2),vecnorm(Rext,2,2))/(d*p.ancho_apoyo_guia_mm);
            presionCasquillo=hypot(frx,frz)/(d*C)+6*vecnorm(parEnGuia,2,2)/(d*C^2);
            indices(:,1:3)=max(indices(:,1:3),[sigmaGuia,presionApoyo,presionCasquillo]);
        end

        ty=p.ancho_raiz_mordaza_y_mm; hz=p.alto_raiz_mordaza_z_mm;
        Mb=M-cross(repmat([p.x_raiz_mordaza_mm,s*(y+ty/2),0],size(F,1),1),F,2);
        sigmaM=abs(F(:,1))/(ty*hz)+6*abs(Mb(:,2))/(ty*hz^2)+6*abs(Mb(:,3))/(hz*ty^2);
        tauM=1.5*vecnorm(F(:,2:3),2,2)/(ty*hz) ...
            +abs(Mb(:,1))/(p.factor_modulo_torsion_mordaza*hz*ty^2);
        indices(:,4)=max(indices(:,4),K*hypot(sigmaM,sqrt(3)*tauM));

        Ml=M-cross(repmat([0,s*y,0],size(F,1),1),F,2);
        sigmaL=abs(F(:,2))/(largoLlave*alturaLlave) ...
            +6*abs(Ml(:,1))/(largoLlave*alturaLlave^2)+6*abs(Ml(:,3))/(alturaLlave*largoLlave^2);
        tauL=1.5*vecnorm(F(:,[1,3]),2,2)/(largoLlave*alturaLlave) ...
            +abs(Ml(:,2))/(0.18*largoLlave*alturaLlave^2);
        indices(:,5)=max(indices(:,5),K*hypot(sigmaL,sqrt(3)*tauL));
    end

    % El alojamiento usa dos llaves insertadas. Cabeceo y traslación se
    % atribuyen a una sola llave. Alabeo y guiñada forman un par entre lados.
    cargaX=abs(F(:,1))+abs(M(:,3))/(2*y);
    cargaZ=abs(F(:,3))+abs(M(:,1))/(2*y);
    pX=cargaX./(e*alturaLlave)+6*abs(M(:,2))./(e*alturaLlave^2);
    pZ=cargaZ./(e*largoLlave)+6*abs(M(:,2))./(e*largoLlave^2);
    indices(:,6)=max(pX,pZ);

    indices=p.factor_fluencia*indices./limites;
    utilizacion=max(indices,[],2);
end

