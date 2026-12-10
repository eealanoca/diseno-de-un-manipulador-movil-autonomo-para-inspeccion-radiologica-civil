"""Cotas y criterios comunes del CAD y del balance mecánico R04."""

from cad.orugas6r.geometria import CONFIG

CARGA = CONFIG.get("carga_r04", {})
MASA_CARGA_KG = CARGA.get("masa_kg", 2.0)
LUZ_CERRADA_MM = 120.0
LUZ_ABIERTA_MM = 130.0
LONGITUD_LLAVE_MM = 18.0
ANCHO_LLAVE_MM = 12.0
PROYECCION_LLAVE_MM = 4.0
HOLGURA_LONGITUD_MM = .4
HOLGURA_ANCHO_MM = .35
PROFUNDIDAD_CAJERA_MM = 5.5
CHAFLAN_LLAVE_MM = .6
FACTOR_FLUENCIA = CARGA.get("factor_fluencia", 3.0)
FACTOR_RETENCION = CARGA.get("factor_retencion", 3.0)
COEF_PRUEBA_ESTATICA = CARGA.get("coef_prueba_estatica", 1.25)
COEF_PRUEBA_DINAMICA = CARGA.get("coef_prueba_dinamica", 1.10)
