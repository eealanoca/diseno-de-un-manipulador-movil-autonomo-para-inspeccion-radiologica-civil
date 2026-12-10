#pragma once
#include <stdint.h>

enum class Modo : uint8_t { Seguro, Transito, Brazo, Descarga };
struct Entradas {
    bool cadena, estiba, pestillo, base_quieta, apoyo_descarga, par_sosten;
    bool confirmar_juntas, confirmar_orugas, retirado, reset;
    Modo orden;
    uint32_t ahora_ms, ultima_orden_ms;
};
struct Salidas {
    uint8_t pwm_juntas, pwm_orugas;
    bool retirar, motor_pinza, habilitar_orugas, habilitar_brazo;
};
struct Estado {
    bool enclavado=true;
    uint32_t inicio_ms=0;
    Modo modo=Modo::Seguro;
};

inline Salidas evaluar(Estado &e,const Entradas &u) {
    Salidas y{};
    const bool enlace=(uint32_t)(u.ahora_ms-u.ultima_orden_ms)<=70;
    const bool admisible=u.cadena && enlace;
    if (!admisible) e.enclavado=true;
    else if (u.reset && u.orden==Modo::Seguro) e.enclavado=false;
    Modo modo=Modo::Seguro;
    if (!e.enclavado && admisible) {
        switch (u.orden) {
        case Modo::Transito:
            if (u.estiba && u.pestillo) modo=Modo::Transito;
            break;
        case Modo::Brazo:
            if (u.base_quieta && u.pestillo && u.par_sosten) modo=Modo::Brazo;
            break;
        case Modo::Descarga:
            if (u.base_quieta && u.apoyo_descarga) modo=Modo::Descarga;
            break;
        default: break;
        }
    }
    if (modo!=e.modo) {e.modo=modo; e.inicio_ms=u.ahora_ms;}
    uint32_t transcurrido=u.ahora_ms-e.inicio_ms;
    if (modo==Modo::Transito) {
        y.pwm_orugas=255;
        y.habilitar_orugas=u.confirmar_orugas && transcurrido>=90;
    }
    if (modo==Modo::Brazo) {
        y.pwm_juntas=transcurrido<150 ? 255 : 76;
        y.habilitar_brazo=u.confirmar_juntas && transcurrido>=150;
    }
    if (modo==Modo::Descarga) {
        y.retirar=true;
        y.motor_pinza=u.retirado;
    }
    return y;
}
