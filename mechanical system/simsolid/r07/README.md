# AETHER R07 para SimSolid

Importar [AETHER_R07_impacto_86ms.step](AETHER_R07_impacto_86ms.step) como un ensamblaje. El STEP AP214 usa milímetros y conserva los grupos y códigos CAD de las 979 posiciones con 992 sólidos. La postura corresponde al pico de fuerza en J6 durante el impacto contra la mesa rígida, a 86,021 ms con el portacarga de 2,00 kg.

## Archivos de trabajo

| Archivo | Uso |
| --- | --- |
| `AETHER_R07_impacto_86ms.step` | Ensamblaje de sólidos para SimSolid. |
| `AETHER_R07_impacto_86ms.FCStd` | Copia editable en FreeCAD, fijada inicialmente en la misma postura. |
| `componentes_r07.csv` | Identificadores, grupos, materiales nominales, masas y recuento de sólidos. |
| `caso_critico_r07.json` | Postura, ejes, gravedad y demandas medidas en el instante de interés. |
| `traza_simscape_impacto_r07.csv` | Serie temporal de referencia para el caso de mesa rígida. |
| `verificacion_geometrica.json` | Revisión del origen, corrección en EQ111 y cotejo independiente del STEP reimportado. |

## Consulta en FreeCAD de los resultados exportados

El [informe técnico vigente, Rev. 10](../estudios_avanzados/Informe_tecnico_ensamble.pdf)
presenta los contornos nativos de von Mises del ensamblaje en el caso
longitudinal positivo, las vistas de fluencia de referencia a 2 g y
las matrices de resultados. Las capturas se conservan en `Esfuerzos`
y `Factor_de_seguridad` del expediente actualizado.

El [paquete de SimSolid](../estudios_avanzados/R07_FreeCAD_y_resultados_sin_CA03_CA04.zip)
contiene cinco STL. En FreeCAD, extraiga y abra por separado el nominal,
la forma deformada por gravedad, la de frenado longitudinal o la lateral,
según el caso que quiera revisar. Las tres deformadas estáticas usan
escala real y coordenadas en milímetros. El STL del primer modo tiene
una amplitud visual de 20 mm.

Los STL conservan las superficies trianguladas. Los CSV llevan
tensiones de von Mises de las sondas y el UNV conserva los vectores
de forma modal en tres puntos. El importador FEM de FreeCAD 1.1.3
genera una malla vacía con ese UNV. Para reproducir el contorno de von Mises
en FreeCAD FEM se requiere un archivo con los valores asociados a los
nodos o elementos, como VTK o VTU. La exportación SSG/STL de SimSolid
2024.1 entrega la geometría deformada. El SSP se consulta en SimSolid.
[Exportación en SimSolid](https://2024.help.altair.com/2024/ss/en_us/topics/simsolid/results/results_export_r.htm)
· [Formatos de FreeCAD](https://github.com/FreeCAD/FreeCAD-documentation/blob/main/wiki/Import_Export.md)

### Tensiones de SimSolid en FreeCAD FEM

El [ejemplo VTU de AETHER](aether_sondas_vertical_2g.vtu) conserva las
36 lecturas originales en 18 coordenadas de las sondas TA01–TA03 del
caso vertical de 2 g, Rev. 05. El máximo puntual es 5,48203 MPa.
`Fila_CSV` identifica la línea del [archivo de resultados](../estudios_avanzados/Nuevos_casos/R07_sondas_Vertical_2g.csv).
Las dos lecturas que comparten una coordenada se guardan en vértices
independientes. Sobre la vista pueden aparecer superpuestas.

En FreeCAD activa **FEM**, abre el VTU como **VTK result object** y
selecciona **Nodes** como modo de visualización y `Von_Mises_MPa` como
campo. Mantén desactivado **Merge Duplicate** para conservar ambos
valores en las posiciones compartidas. El STL nominal del mismo
estudio puede abrirse como referencia en el mismo documento.
[Preferencias VTK de FreeCAD](https://github.com/FreeCAD/FreeCAD-documentation/blob/main/wiki/Import_Export_Preferences.md#vtk)

### Consultar más puntos del estudio integral

1. Abre `R07_gravedad_integral.ssp` del USB en SimSolid. Exporta el STL
   del mismo ensamblaje con factor de deformación cero y unidades en mm.
2. Ejecuta `preparar` desde la raíz del repositorio e importa el CSV
   con **Assembly → Import datum points**. El número de muestras es
   ajustable. SimSolid proyecta cada punto a la cara más próxima.
   Revisa la pieza asignada cerca de contactos y añade puntos específicos
   en los componentes pequeños o en las zonas de interés.
3. En el resultado de gravedad ejecuta **Pick Info → Datum point set →
   Save to CSV → Save all**. Exporta en el marco global, con cotas en
   mm, tensiones en MPa y los encabezados originales de SimSolid en
   inglés. Ejecuta `convertir` y abre en FreeCAD el STL nominal y el VTU
   del mismo estudio.

```sh
python3 'mechanical system/scripts/convertir_sondas_simsolid_freecad.py' \
  preparar integral_nominal.stl puntos_integral.csv --muestras 5000
python3 'mechanical system/scripts/convertir_sondas_simsolid_freecad.py' \
  convertir resultado_integral.csv aether_sondas_integral.vtu
```

El VTU contiene los valores consultados en sus coordenadas de exportación.
Para generar contornos de un caso adicional, abre su SSP en SimSolid,
muestra todo el ensamblaje y selecciona **Von Mises** en MPa.
Exporta los marcadores isométrico y lateral como PNG con la misma escala.
[Importación de puntos](https://2024.help.altair.com/2024/ss/en_us/topics/simsolid/assembly/datum_points_import_t.htm)
· [Consulta de resultados](https://2024.help.altair.com/2024/ss/en_us/topics/simsolid/results/pick_point_info_t.htm)
· [Exportación de imágenes](https://2024.help.altair.com/2024/ss/en_us/topics/simsolid/results/export_results_images_animations_t.htm)

## Importación y primera comprobación estructural

- Selecciona **Import from file** y elige el STEP. Usa milímetros y un lector STEP compatible. En **Assembly**, ejecuta **Check Geometry Defects** y revisa los solapes y las autointersecciones que informe tu versión del lector. [Formatos de geometría de Altair](https://2024.help.altair.com/2024/ss/en_us/topics/simsolid/geometry/file_handling_and_formats_r.htm) · [Comprobación del modelo](https://help.altair.com/ss/en_us/topics/simsolid/faq/geometry_faq_r.htm)
- Asigna las propiedades de material por código con `componentes_r07.csv`. Los módulos del proveedor identificados como `Conjunto` requieren propiedades efectivas si participarán en la rigidez. La columna `identificadores_STEP` especifica los sufijos de los componentes con varios cuerpos, como `EQ111_S06`. Coteja la masa nominal total de **40,035 kg** con la masa resultante de tu asignación.
- Revisa las conexiones automáticas. Usa uniones rígidas en las interfaces fijas del casco y el pedestal, contactos apropiados en los alojamientos y apoyos giratorios, y contacto separable donde la pinza apoya sobre el portacarga. En J5 identifica `AR20`, `AR22`, `AB5CI`, `AB5CE` y `AB5CB01` a `AB5CB08`. [Tipos de conexión de Altair](https://help.altair.com/ss/en_us/topics/simsolid/faq/connections_faq_r.htm)
- Para una comprobación estática inicial del conjunto completo, aplica gravedad en **−Z**. Si quieres reproducir el apoyo idealizado del estudio anterior, restringe los parches exteriores inferiores de `CH03I` y `CH03D`, cerca de los apoyos de las orugas. Usa como referencia **|x| > 103 mm, z < 103 mm, y ≈ ±138 mm** en el marco global. Con la masa nominal, la suma vertical de las reacciones debe aproximarse a **392,61 N**. [Flujo de análisis estructural de Altair](https://2025.help.altair.com/2025.1/ss/en_us/topics/tutorials/ss/static_structural_design_study_1_r.htm)

## Carga del impacto de referencia

La normal medida de la mesa sobre el portacarga es **1.403,11 N** en la muestra de 86,021 ms. Para reconstruir el impacto completo, usa la traza y representa los contactos y las condiciones inerciales del ensayo. El torsor de J6 es una carga de interfaz interna. En el modelo proximal que condensó la brida, la pinza y el portacarga, se aplicó en AR23 con origen global **(614,365; 0,053; 871,127) mm**, fuerza **(−309,62; −3,54; 778,96) N** y momento **(1,275; −12,875; 0,658) N·m**. Usa ese torsor solo para reconstruir el modelo proximal condensado. Los valores precisos están en `caso_critico_r07.json`.

## Corrección de geometría

Se retiraron **34,938 mm³** de volumen compartido entre los sólidos 6 y 7 de la carcasa comercial de cámara `EQ111`. El sólido 6 se recortó contra el 7. Se conservaron los 13 sólidos de la cámara, su envolvente exterior y su masa nominal. La validación geométrica se hizo en FreeCAD/OpenCASCADE sobre la copia y su STEP reimportado. `AR22` conserva la geometría nominal del R07. El radio de 0,40 mm se estudió antes como variante del chavetero. La detección de defectos de teselación y el estado de las conexiones se comprueban en SimSolid tras importar.
