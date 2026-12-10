# Adquisición gamma en el banco AETHER

Mirion identifica la STHF-R EM84483, el cable PC USB EM78466 y el intervalo
de 1 mSv/h a 1000 Sv/h. Para un cambio de factor diez por encima de 1 mSv/h,
el tiempo de respuesta declarado es inferior a 1 s. Son magnitudes
distintas del período de publicación seleccionable en CSP-PL, que empieza
en 250 ms. [Ficha STHF-R](https://assets-mirion.mirion.com/prod-20220822/cms4_mirion/files/pdf/spec-sheets/c39078_sthf-r_super_spec_2.pdf)

La ficha SPC-88-EN-B identifica Windows XP, 7 y XP Embedded en su lista
de compatibilidad, que denomina no exhaustiva. Cita C++ y .NET, y
ejemplos para C++ y C#. La documentación pública consultada al
02/12/2026 carece de una versión Linux ARM64 del controlador EM78466 o
la biblioteca CSP-PL EM89696. También quedan por confirmar la versión
actual de Windows, su arquitectura admitida y los requisitos del SDK.
[Ficha CSP-PL](https://assets-mirion.mirion.com/prod-20220822/cms4_mirion/files/pdf/spec-sheets/csp-pl-data-sheet.pdf)

## Integración prevista

| Tramo | Implementación |
| --- | --- |
| STHF-R a estación de adquisición | EM78466 conectado a una estación Windows con la combinación de controlador, SDK y arquitectura confirmada por Mirion para el lote. El código de adquisición se implementa con los ejemplos y la API entregados con CSP-PL. |
| Estación a Raspberry Pi | El publicador de la estación normaliza cada actualización en una trama AETHER. Un enlace autenticado transporta las tramas y expone el servidor solo en la interfaz local de la Pi. El banco usa un servidor TCP local. |
| Raspberry Pi a ROS 2 | `aether_mirion` verifica origen, rango, unidad, orden y vigencia. Publica estado y observaciones en `aether/mirion/diagnostico`, con marco `dosimetro_link`. |

CSP-COM Ethernet EM83442 y EM90284 permite llevar una sonda compatible
a la estación por red. La biblioteca CSP-PL sigue administrando la
conexión, el descubrimiento y la recuperación. El uso con STHF-R y
su cable específico requiere confirmación del fabricante. La opción
Ethernet facilita el montaje remoto de la estación sin requerir una
interfaz CSP en Linux.
[CSP-COM](https://www.mirion.com/products/technologies/health-physics-radiation-safety-instruments/portable-radiation-measurement/handheld-health-physics-instruments/csp-com-communication-module-for-csp-probes)

## Formato de intercambio AETHER v1

Una trama UTF-8 por línea, con hasta 2048 bytes antes del salto. La
estación genera una sesión distinta en cada inicio y numera los registros
en orden. `t_unix_ns` es el instante de adquisición en el reloj de la
estación, en nanosegundos desde la época Unix. Si la API aporta solo el
instante de actualización en el anfitrión, se conserva ese instante
en el registro de integración. Los relojes deben sincronizarse y debe
medirse su diferencia antes del ensayo. En el banco, el emisor registra
el instante al producir cada muestra de prueba.

```json
{"version":1,"sonda":"STHF-R-EM84483","origen":"registro","sesion":"banco01","secuencia":0,"t_unix_ns":1700000000000000000,"unidad":"mSv/h","valor":1500,"estado":"valida"}
```

Las unidades admitidas son `Sv/h`, `mSv/h` y `uSv/h`. El receptor
normaliza a `Sv/h`. Los estados `saturada`, `sin_lectura` y `fallo`
llevan `valor: null`. El techo de 1000 Sv/h se trata como saturación
para el banco. Las tasas por debajo del rango de medida se marcan
como inválidas. El sello de ejemplo solo ilustra el formato.

El modo `registro` se usa para ensayos y exige su propio archivo de
estado. El modo `csp_pl` queda reservado para una estación con la
adquisición confirmada. El tipo de origen se comprueba por configuración.
La autenticidad del productor depende del acceso al puerto local,
las credenciales del túnel y el control de la estación.

## Vigencia y persistencia

La vigilancia usa la edad de la muestra y un reloj monotónico local.
Los parámetros iniciales del banco son 1,5 s de caducidad y 0,10 s de
adelanto tolerado del reloj de origen. Ambos son criterios del banco
pendientes de verificar con el SDK y la latencia real. Un salto de
secuencia, lectura inválida, cambio de sesión, desconexión tras
recibir datos o reinicio enclava la interrupción del tramo. La llegada
de nuevas mediciones puede restaurar la vigencia de una lectura. En
el mismo registro persisten el enclavamiento y el total observado.

La acumulación por trapecios conserva intervalos consecutivos válidos
y usa los sellos de adquisición. Se publica en Sv y representa solo
la parte observada por el instrumento. El presupuesto de exposición
de electrónica emplea la dosis en el material del componente con su
propio modelo. Los estados se guardan por reemplazo atómico y con
exclusión de otros procesos que usen el mismo archivo. Para un nuevo
ensayo autorizado se conserva el archivo anterior y se crea uno
específico del ensayo, sin recuperar la autorización del tramo previo.

## Reproducción

Desde la raíz del repositorio, con Python 3.10 o posterior y TCP local disponible:

```bash
cd 'control cinematica dinamica/software/e02/ros2/aether_e02'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s test -p 'prueba_mirion_pasarela.py' -v
```

La prueba TCP abre un puerto efímero de bucle invertido y reproduce
fragmentación, trama inválida y desconexión. Los restantes ensayos
cubren unidades, saturación, recuperación, datos repetidos, desfase,
caducidad, integración y reinicio. El piloto de seis pruebas completó
en 0,14 s y 16 000 KiB de memoria pico en el anfitrión. La adquisición
física, el SDK del proveedor y el destino ARM64 se verifican por separado.
