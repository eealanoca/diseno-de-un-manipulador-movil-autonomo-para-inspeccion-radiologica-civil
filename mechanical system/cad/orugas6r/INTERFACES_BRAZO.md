# Interfaces mecánicas del brazo 6R

El brazo conserva el accionamiento planetario directo de sus ejes, con los elementos de conexión representados en el CAD. Los rodamientos de apoyo descargan parte de las fuerzas radiales de los actuadores y las chavetas transmiten par de los árboles J2/J3 a los cubos. La unión del hombro, el codo y la muñeca debe poder desmontarse con la herramienta fuera de la celda de trabajo.

## Hombro J2 y codo J3

| Eje | Actuador de referencia | Montaje al eslabón anterior | Acople al eslabón siguiente |
| --- | --- | --- | --- |
| J2 | CubeMars AK80-64 KV80, 48 N·m nominales, reducción 64:1 y cuerpo Ø98 × 61,9 mm | Corona centrada en la cara frontal del estator, a 8 mm de la punta, con ocho M3 en Ø89 mm. | Flange de seis M4 en Ø28 mm y piloto Ø21 mm. Árbol con chaveta, cubo, rodamiento libre Ø20 × Ø37 × 9 mm, arandela y tuerca ranurada. |
| J3 | CubeMars AK10-9 V2.0 KV60, 18 N·m nominales, reducción 9:1 y cuerpo Ø98 × 61,7 mm | Corona centrada en la cara frontal del estator, a 10,2 mm de la punta, con seis M4 en Ø90 mm. | Flange de seis M4 en Ø24 mm y piloto Ø18 mm. Árbol con chaveta, cubo y rodamiento Ø20 × Ø37 × 9 mm alojado en una horquilla de apoyo independiente. |

La geometría de catálogo da la posición de las caras, los agujeros y el piloto. El ajuste nominal contra los pilotos se deja con holgura de montaje. Las profundidades modeladas de los tornillos dejan margen respecto de los fondos CAD. La rosca se representa por su diámetro de núcleo o el paso de montaje. Los calibres ISO, las tolerancias de asiento y los pares de apriete requieren confirmación de proveedor. El archivo oficial AK80 no nombra por separado estator y rotor como sólidos de montaje. El generador separa la zona giratoria alrededor de la costura visible mediante una operación reversible en el archivo derivado. Para AK10 conserva también el segundo sólido del conjunto posterior. El volumen de cada original se contrasta con la suma de los cuerpos resultantes y la masa de catálogo se reparte por volumen a efectos del modelo dinámico. [AK80-64, CubeMars](https://www.cubemars.com/goods.php?id=1143) · [Dibujo 2D AK10-9 V2.0, CubeMars](https://www.cubemars.com/data/cms/202602/ak10-9-v2-0-robotic-actuator-2d-drawing.pdf) · [Ficha AK10-9 V2.0 KV60, CubeMars](https://img.cubemars.com/products/cubemars-product-parameter/AK10-9-V2.0-KV60.pdf)

Para descarga de apoyo se reserva la envolvente de un rodamiento 61904-2Z. Los aros, las bolas y los dos escudos se dibujan por separado para explicar el camino de cargas. Su disposición interna es representativa. Para calcular vida, deformación o pérdidas se necesita la referencia seleccionada, los esfuerzos de reacción y el ciclo de servicio. [SKF W 61904-2Z](https://www.skf.com/il/productinfo/productid-W%2061904-2Z)

## Muñeca y materiales

- J4 incluye acceso de tornillos desde el antebrazo y desde la cara de horquilla. El adaptador rodea el paso de cable, con el disco de salida unido al eslabón móvil.
- J5 tiene cartucho de lado libre con envolvente 6702ZZ, asiento Ø21 × 4 mm, arandela y tuerca de retención. El árbol atraviesa diámetros escalonados, con el extremo de Ø15 mm hacia el rodamiento.
- J6 utiliza el piloto de registro en la brida y conserva el acceso de sujeción desde la cara interna de la herramienta. El detalle del patrón debe leerse junto con el montaje de la pinza.
- Los adaptadores se modelan en aluminio 6061-T6. Los árboles, los tornillos, las chavetas, las superficies rodantes y sus escudos se representan en acero. Los escudos metálicos eliminan una junta radial de elastómero del concepto de apoyo, pero la selección de grasa, aislamiento y conectores requiere verificar dosis acumulada, temperatura y compatibilidad con limpieza.

[Plano AK45-10 de CubeMars](https://www.cubemars.com/images/file/20250414/1744618116828042.pdf) · [Envolvente 6702ZZ, catálogo Misumi](https://my.misumi-ec.com/pdf/fa/2011/p1_0909.pdf)
