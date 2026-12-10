# Refrigeración del gabinete E04

La revisión parte de AETHER-R07-E02 y conserva sus marcos de navegación. El convertidor Cincon CHB500W-24S24N y su portadora E03 se montan del lado interior. El HBL210 nominal de Cincon y el 9GA0424P3G001 de Sanyo Denki se modelaron a partir de las dimensiones publicadas. La aleación 6063 para el perfil del disipador se asignó para el modelo. Confirmar el acabado y la aleación al recibir la pieza.

El aire exterior circula en +Y. Los dos dominios de aire quedan separados por TH04, TH05 y las arandelas de sellado de paso. El modelo fluido representa el ventilador mediante su curva y las rejillas mediante una pérdida localizada. Los 5,28 W del ventilador se consideran en la entrada del conducto. La implementación de alimentación, mando PWM y lectura de tacómetro de FV01 corresponde al ramal auxiliar.

## Entradas y archivos

- `configuracion.json` contiene geometría, catálogo y condición de carga. El ajuste del conducto usa puntos digitizados de la curva con PWM al 100 %. La densidad de referencia para escalar la curva se estimó a 25 °C.
- `../../estudios/fase9_e04/` contiene el CAD editable, módulo en STEP, planos A3, balance, cortes y registro de montaje. `casos_openfoam_e04.tar.gz` contiene los cinco casos ejecutados con los diccionarios, registros de mallado y solución, los dos últimos estados de cada caso y la malla nativa.
- Los valores de los `NPZ` corresponden a centros de celda. Los grupos `nom` y `tol` son los puntos de operación. `medio` y `fino` se comparan a 8,15 L/s. En el ducto, coordenadas `C` y velocidad `U` se expresan en los ejes locales (s,b,n) en m y m/s. s sigue +Y, b sigue +Z y n sigue +X desde la base de aletas. `p` es presión cinemática y `theta` es temperatura adimensional. En el grupo `cerrado` se usan los ejes CAD, con `T` en °C. Las figuras interpolan los centros para visualizar los cortes y dejan en blanco el sólido atravesado.

## Reproducción

Desde la raíz del proyecto, extraer en un temporal con el espacio libre verificado.

```bash
fuentes='mechanical system/cad/refrigeracion_e04'
salida='mechanical system/estudios/fase9_e04'
casos=$(mktemp -d /tmp/aether_e04.XXXXXX)
tar -xzf "$salida/casos_openfoam_e04.tar.gz" -C "$casos"
mkdir "$casos/exportacion"
MPLCONFIGDIR="$casos" /usr/bin/python3 "$fuentes/resultados.py" "$casos" "$casos/exportacion"
```

Para recalcular, usar OpenFOAM Foundation 14. La variable `AETHER_OPENFOAM_DIR` admite cambiar la instalación local. Usar destinos nuevos para conservar estados anteriores.

```bash
nuevo=$(mktemp -d /tmp/aether_e04_calculo.XXXXXX)
/usr/bin/python3 "$fuentes/caso_foam.py" "$nuevo/fv_punto" --h 1.55 --caudal 8.03 --iter 400
/usr/bin/python3 "$fuentes/caso_foam.py" "$nuevo/fv_sens_f" --h 1.55 --caudal 7.13 --iter 460
/usr/bin/python3 "$fuentes/caso_foam.py" "$nuevo/fv_nom_m" --h 2.05 --caudal 8.15 --iter 460
/usr/bin/python3 "$fuentes/caso_foam.py" "$nuevo/fv_nom_f" --h 1.55 --caudal 8.15 --iter 460
for caso in fv_punto fv_sens_f fv_nom_m fv_nom_f; do
    bash "$fuentes/correr_foam.sh" "$nuevo/$caso"
done
/usr/bin/python3 "$fuentes/caso_interior.py" "$nuevo/interior_fino" --h 10 --iter 440
bash "$fuentes/correr_foam.sh" "$nuevo/interior_fino" "$nuevo/fv_punto"
mkdir "$nuevo/exportacion"
MPLCONFIGDIR="$nuevo" /usr/bin/python3 "$fuentes/resultados.py" "$nuevo" "$nuevo/exportacion"
```

Para regenerar CAD y láminas, ejecutar `integrar_cad.py` con el intérprete de FreeCAD 1.1.3 y, después, `/usr/bin/python3 "$fuentes/planos.py" "$salida"`. Volver a compilar la tesis con `./scripts/build_docs.sh`. El CAD, los planos y las entradas se deben revisar en conjunto al variar el montaje.

## Alcance de la verificación

La simulación exterior usa régimen permanente, aletas de sección rectangular en la malla, dos rejillas representadas por \(K=1,4\) y un punto de ventilador cotejado con su curva. En nominal y tolerancias, los residuos de presión vent./sistema fueron +1,34 y −5,56 Pa. Las dos resoluciones cambian 0,80 % en presión y 7,94 % en conductancia de pared. El cálculo interior transfiere en una dirección el mapa calculado del frente a un dominio Boussinesq con obstáculos simplificados. Las conductividades de interfaz, sus resistencias de contacto y los coeficientes del casco son hipótesis de diseño.

La alternativa 9GA0424P6G001 de 20 mm se descartó tras una comparación preliminar de presión y caudal. La primera verificación geométrica E04 detectó 12 penetraciones de los apoyos M4. Se corrigió el patrón y se repitió la verificación final. La malla piloto se rehízo al detectar celdas degeneradas en la punta de las aletas. Quedan pendientes los ensayos de banco de caudal, sellado y temperatura, el ramal de alimentación de FV01 y la cualificación de los materiales.
