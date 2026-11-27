#ifndef MOTORES_H
#define MOTORES_H

#include <stdint.h>

// Timer0 en Fast PWM de 8 bits, N = 64 -> ~976 Hz en PD6 y PD5
void motores_init(void);

// Velocidad de cada rueda en -255 +255 (signo = sentido)
void motores_set(int16_t izq, int16_t der);

// Mezcla diferencial: v = avanzar, w = girar, ambos en -255 +255.
void manejar(int16_t v, int16_t w);

void motores_parar(void);

#endif
