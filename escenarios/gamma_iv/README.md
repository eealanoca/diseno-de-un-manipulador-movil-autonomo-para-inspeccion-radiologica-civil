# M05 | Irradiador gamma panorámico de categoría IV

La sección 3.6 y la figura 3 de SSG-8 del OIEA definen la categoría IV.
Se representa una celda de acceso controlado con exposición en aire
y almacenamiento sumergido en una piscina. El catálogo conceptual
mantiene la misión de recuperación del portacarga inerte de 2 kg.
El robot espera en la base cuando se exigen datos calificados de
las referencias exactas. La maniobra del escenario de sensibilidad
usa análogos ya identificados en M04.

## Abrir

El expediente está en control cinematica dinamica/estudios/gamma_iv.
Abrir visor_gamma_iv.html localmente en un navegador con WebGL.
Los controles permiten cambiar la posición del portafuente, ver la
piscina, conmutar las seis isosuperficies y superponer muestras
de OpenMC. El tiempo del robot corresponde al caso elevado. Abrir
mision_gamma_iv_3d.mp4 para reproducirlo con dos cámaras.

Para análisis tridimensional, ParaView puede leer campo_visual.vti.
El campo tasa_visual_Gy_h es para presentación. El campo soporte
separa el dominio interpolado de los sólidos y las zonas sin
estimación. campo_openmc.vtr y campo_sumergido_openmc.vtr conservan
las tallas nativas y la desviación en aire. Los NPZ y archivos de
estado de la piscina quedan en sumergido. Los SDF nombran el estado
de la puerta y el portafuente. El SLX se entrega con su planta de
nueve ejes, cuyas mallas dependen del URDF E02.

## Regenerar

Los comandos se ejecutan desde la raíz del repositorio.

    export AETHER_CONFIG_MISION="$PWD/escenarios/gamma_iv/configuracion.json"
    export AETHER_ESTUDIO_IRRADIADOR="$PWD/control cinematica dinamica/estudios/gamma_iv"
    export AETHER_RECINTO_CFD="$PWD/escenarios/gamma_iv/recinto.json"
    export OPENBLAS_NUM_THREADS=1
    fuente='control cinematica dinamica/software/irradiador'
    py="$HOME/anaconda3/envs/openmc_0_16_0/bin/python"
    indice="$HOME/Documents/personal_projects/IRRADIUM/nuclear-data/cross_sections.xml"
    export UCX_TLS=self OMP_NUM_THREADS=1 OPENMC_CROSS_SECTIONS="$indice"

    "$py" escenarios/gamma_iv/calcular_campo.py "$AETHER_ESTUDIO_IRRADIADOR/campo" \
      --datos "$indice" --estado elevado --lotes 32 --particulas 30000
    "$py" escenarios/gamma_iv/calcular_campo.py "$AETHER_ESTUDIO_IRRADIADOR/sumergido" \
      --datos "$indice" --estado sumergido --lotes 32 --particulas 30000
    /usr/bin/python3 "$fuente/mision_m04.py"
    /usr/bin/python3 "$fuente/escena.py"

Usar ventilacion.py de escenarios/irradiador con un temporal nuevo
y las opciones --paso .32 --iteraciones 260. Ejecutar correr_foam.sh
de la revisión E04 sobre el directorio generado. Repetir
ventilacion.py con --extraer y el subdirectorio ventilacion
del estudio. El caso OpenFOAM y sus registros están en el TAR.

En MATLAB R2025b, añadir control cinematica dinamica/matlab/irradiador
al path y ejecutar simular_m04(carpeta,false,'m05'), con carpeta
igual a AETHER_ESTUDIO_IRRADIADOR. Para las últimas salidas:

    /usr/bin/python3 escenarios/gamma_iv/campo_visual.py "$AETHER_ESTUDIO_IRRADIADOR"
    /usr/bin/python3 "$fuente/visualizar_gamma_iv.py"
    /usr/bin/python3 escenarios/gamma_iv/verificar.py "$AETHER_ESTUDIO_IRRADIADOR"
    /usr/bin/python3 "$fuente/reproducir_m04.py" --archivo "$AETHER_ESTUDIO_IRRADIADOR/mision_gamma_iv_3d.mp4"
    ./scripts/build_docs.sh

El campo de aire sumergido sin tallas no permite cuantificar
la tasa residual. La geometría se usa como banco virtual y el
presupuesto no acredita resistencia radiológica de AETHER.
