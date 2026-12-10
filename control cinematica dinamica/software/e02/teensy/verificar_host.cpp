#include "seguridad_e02/seguridad.h"
#include <cassert>

int main() {
    Estado e;
    Entradas u{true,true,true,true,true,true,true,true,false,true,Modo::Seguro,0,0};
    assert(!evaluar(e,u).habilitar_orugas && !e.enclavado);
    u.reset=false; u.orden=Modo::Transito;
    assert(evaluar(e,u).pwm_orugas==255);
    u.ahora_ms=100; u.ultima_orden_ms=100;
    auto y=evaluar(e,u);
    assert(y.habilitar_orugas && y.pwm_juntas==0);
    u.estiba=false;
    assert(!evaluar(e,u).habilitar_orugas && evaluar(e,u).pwm_orugas==0);
    u.orden=Modo::Brazo;
    assert(evaluar(e,u).pwm_juntas==255);
    u.ahora_ms=260; u.ultima_orden_ms=250;
    y=evaluar(e,u);
    assert(y.habilitar_brazo && y.pwm_juntas==76 && !y.habilitar_orugas);
    u.orden=Modo::Descarga;
    assert(evaluar(e,u).retirar && !evaluar(e,u).motor_pinza);
    u.retirado=true;
    assert(evaluar(e,u).motor_pinza);
    u.ahora_ms=400;
    y=evaluar(e,u);
    assert(e.enclavado && !y.retirar && !y.motor_pinza);
    u.ultima_orden_ms=400;
    assert(!evaluar(e,u).retirar);
}
