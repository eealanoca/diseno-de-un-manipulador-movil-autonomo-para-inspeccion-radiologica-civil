# Portadora E03 y balance térmico de U1

Abrir [el proyecto KiCad](portadora/portadora_e03.kicad_pro). El esquema,
PCB, reglas y bibliotecas están en `portadora`. El generador vuelve a
escribir los archivos a partir del pinout, las huellas y las rutas declaradas
en Python. Para conservar modificaciones manuales, editar primero
`generar_portadora.py` o evitar regenerar sobre las fuentes editadas.

La tarjeta PC01 mantiene la envolvente de 90 × 73 mm del CAD E02. Con
dos capas de 70 µm, FR-4 y acabado ENIG, encamina W01 (6 mm²) y W02 (4 mm²)
por pares de taladros metalizados de 4 mm. El amarre del arnés transfiere
el esfuerzo mecánico al bastidor. Las redes primarias y secundarias están
separadas por una regla de 3,2 mm. La inserción metálica FG se vincula al
bastidor mediante la fijación del módulo. La conexión de FG y el filtro
de entrada se verifican con el gabinete y arnés real. J3 se cablea al
contacto normalmente abierto del permiso. El sufijo Cincon N mantiene
U1 apagado con el contacto abierto.

| Código | Modelo | Función |
| --- | --- | --- |
| U1 | Cincon CHB500W-24S24N | Conversión a 24 V y sensado local |
| C1 | TDK B41231B9228M060 | 2.200 µF, 100 V, 25,4 × 40 mm, externo en J4 |
| C2 | Murata GRM31CR71H105KA61L | 1 µF, 50 V, 1210 |
| C3, C4 | KEMET T598D106M050ATW090 | 10 µF, 50 V, 90 mΩ cada uno, en paralelo |
| HS1 | Cincon HBL210 (M-C308), PH01 y K308W | Disipador longitudinal de 21 mm, interfaz de 0,25 mm y fijaciones M3 |

## Reproducción

```sh
python3 'electrical system/e03/generar_portadora.py'
'electrical system/e03/verificar_kicad.sh'
/usr/bin/python3 'electrical system/e03/verificar_termica.py'
```

Se usó KiCad 10.0.8 con las severidades por defecto y todos los niveles
de reporte habilitados. ERC registró 0 hallazgos. DRC registró 0
hallazgos, 0 conexiones pendientes y 0 discrepancias con el esquema.
Los resultados son [ERC](../estudios/e03/erc.json),
[DRC](../estudios/e03/drc.json), [huellas SHA-256](../estudios/e03/sha256_diseno.txt),
[auditoría de redes](../estudios/e03/redes.xml) y
[Gerber más taladros PTH/NPTH](../estudios/e03/gerber).

El [modelo térmico](../estudios/e03/termica_e03.json) usa la nota Cincon V14.
A 402 W y 40 °C de entrada, el HBL210 con 2,5 m/s en las aletas
da 81,09 °C nominales y 92,57 °C con η = 0,89 y resistencia incrementada
en 15 %. La cota de diseño es 95 °C. Al perder flujo, se simula
reducir el bus a 85 W en 1 s y mantener solo las funciones admisibles
en modo seguro. La temperatura máxima calculada es 92,58 °C.
La interfaz térmica y las capacidades son estimadas. El gabinete E02
tiene un montaje de 2 mm en la cara térmica de U1. Hace falta adaptar
el alojamiento de HS1 y verificar flujo, gradiente térmico, ondulación
y calentamiento de conexiones antes de liberar la fabricación.

Para reproducir el contraste en MATLAB R2025b, añadir este directorio
al path y ejecutar simscape_termica_e03. El
[modelo SLX](../estudios/e03/aether_termica_e03.slx) conserva la red de
bloques térmicos. El script ejecuta los casos nominal y de pérdida
de flujo. El [resultado nativo](../estudios/e03/simscape_termica_e03.json)
registra 81,08 °C nominales, 92,58 °C de pico y 87,13 °C al estabilizarse.
La discrepancia máxima con la formulación de referencia es inferior
a 0,05 K. Las dos integraciones comparten parámetros y condiciones.
