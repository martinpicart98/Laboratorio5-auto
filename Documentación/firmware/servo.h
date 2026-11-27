#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

#define SERVO_PWM   PB1 // OC1A (D9)

void servo_init(void);
void mover_servo_grados(uint16_t angulo);

#include <stdbool.h>

// Arranca abierta. Con conservar = true (reinicio por watchdog) recupera el
// angulo que tenia antes del reinicio, si el dato guardado es valido.
void pinza_init(bool conservar);
void pinza_objetivo_pct(uint8_t pct);   // 0 = abierta ... 100 = cerrada
void pinza_tarea_20ms(void);            // acerca 2 grados al objetivo

#endif
