# Figuras Simulink y contacto de AETHER M15

El diagrama se exporta del modelo que ejecutó M14. El exportador cambia
la disposición en memoria, comprueba las conexiones y cierra el modelo
sin guardarlo. Las curvas de contacto se regeneran desde el CSV M14.
Las leyendas quedan fuera de los ejes.

Ejecutar desde la raíz del proyecto en MATLAB R2025b.

```matlab
base = fullfile(pwd,'control cinematica dinamica');
addpath(fullfile(base,'matlab','js6300'));
m14 = fullfile(base,'estudios','js6300_m14');
salida = fullfile(base,'estudios','js6300_m15','documentacion');
exportar_diagrama_m15(fullfile(m14,'aether_js6300_lazo_cerrado.slx'),salida);
graficar_contacto_m14(m14,salida);
```

`simulink_navegacion.json` declara los tipos de bloque, las conexiones
y el paso fijo de 0,20 s. `contacto_orugas.pdf` conserva los datos
medidos por Gazebo y desplaza las leyendas fuera de las curvas.
