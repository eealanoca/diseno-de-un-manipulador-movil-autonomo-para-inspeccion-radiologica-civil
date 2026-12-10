#include "seguridad.h"

// Sensores secos u optoaislados. Un circuito abierto lee HIGH y niega permiso.
const int cadena=2, reset=3, estiba=4, pestillo=5, quieta=6, apoyo=7, sosten=8;
const int freno_j=9, freno_o=10, retirado=11;
const int pwm_j[]={24,25,28}, pwm_o[]={29,30}, pwm_pestillo=31, pwm_pinza=33;
Estado estado;
Modo orden=Modo::Seguro;
uint32_t ultimo=0, ultimo_reporte=0;
bool reset_anterior=false, trama_larga=false;
char byte_orden='\0';

void setup() {
  const int entradas[]={cadena,reset,estiba,pestillo,quieta,apoyo,sosten,freno_j,freno_o,retirado};
  for (auto pin:entradas) pinMode(pin,INPUT_PULLUP);
  for (auto pin:pwm_j) { pinMode(pin,OUTPUT); digitalWrite(pin,LOW); }
  for (auto pin:pwm_o) { pinMode(pin,OUTPUT); digitalWrite(pin,LOW); }
  pinMode(pwm_pestillo,OUTPUT); digitalWrite(pwm_pestillo,LOW);
  pinMode(pwm_pinza,OUTPUT); digitalWrite(pwm_pinza,LOW);
  analogWriteResolution(8);
  Serial.begin(115200);
}

bool contacto(int pin) { return digitalRead(pin)==LOW; }

void recibir(uint32_t ahora) {
  for (int i=0; i<24 && Serial.available(); i++) {
    char c=Serial.read();
    if (c=='\r') continue;
    if (c!='\n') {
      if (byte_orden!='\0') trama_larga=true;
      byte_orden=c;
      continue;
    }
    if (!trama_larga) {
      switch(byte_orden) {
      case 'S': orden=Modo::Seguro; ultimo=ahora; break;
      case 'T': orden=Modo::Transito; ultimo=ahora; break;
      case 'A': orden=Modo::Brazo; ultimo=ahora; break;
      case 'D': orden=Modo::Descarga; ultimo=ahora; break;
      }
    }
    byte_orden='\0'; trama_larga=false;
  }
}

void loop() {
  uint32_t ahora=millis();
  recibir(ahora);
  bool r=contacto(reset);
  Entradas u{contacto(cadena),contacto(estiba),contacto(pestillo),contacto(quieta),
    contacto(apoyo),contacto(sosten),contacto(freno_j),contacto(freno_o),contacto(retirado),
    r&&!reset_anterior,orden,ahora,ultimo};
  reset_anterior=r;
  Salidas y=evaluar(estado,u);
  for (auto pin:pwm_j) analogWrite(pin,y.pwm_juntas);
  for (auto pin:pwm_o) analogWrite(pin,y.pwm_orugas);
  digitalWrite(pwm_pestillo,y.retirar);
  analogWrite(pwm_pinza,y.motor_pinza ? 100 : 0);
  if (ahora-ultimo_reporte>=25 && Serial.availableForWrite()>=32) {
    ultimo_reporte=ahora;
    Serial.printf("E02,%d,%d,%d,%d,%d\n", !estado.enclavado && u.cadena,
      u.estiba,u.pestillo,y.habilitar_orugas,y.habilitar_brazo);
  }
}
