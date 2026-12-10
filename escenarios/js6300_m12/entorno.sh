# Ejecutar con source desde la raíz del proyecto.
export AETHER_CONFIG_MISION="$PWD/escenarios/js6300_m12/configuracion.json"
export AETHER_ESCENARIO_GAMMA="$PWD/escenarios/js6300_m12"
export AETHER_RECINTO_CFD="$AETHER_ESCENARIO_GAMMA/recinto.json"
export AETHER_ESTUDIO_IRRADIADOR="$PWD/control cinematica dinamica/estudios/js6300_m12"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 UCX_TLS=self
