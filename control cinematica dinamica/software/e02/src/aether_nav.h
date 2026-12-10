#ifndef AETHER_NAV_H
#define AETHER_NAV_H
enum {AETHER_NSTATE=8, AETHER_NINPUT=16, AETHER_NOUTPUT=10};
enum aether_status {MARCHA=0, PARO_ENCLAVADO=1, DATOS_VENCIDOS=2, OBSTACULO=3,
                    BRAZO_O_PINZA=4, META=5};
void aether_nav(const double estado[AETHER_NSTATE], const double entrada[AETHER_NINPUT],
                double salida[AETHER_NOUTPUT]);
void aether_nav_geometria(const double estado[AETHER_NSTATE],
                         const double entrada[AETHER_NINPUT],
                         double salida[AETHER_NOUTPUT], double radio, double via);
#endif
