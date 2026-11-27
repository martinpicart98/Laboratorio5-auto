#include "servo.h"
#include <avr/io.h>

void servo_init(void) {
	DDRB |= (1 << SERVO_PWM);
	TCCR1A = (1 << COM1A1) | (1 << WGM11);				// modo 14: fast PWM, TOP = ICR1
	TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);	// prescaler 8 -> 0,5 us por cuenta
	ICR1 = 39999;										// periodo de 20 ms (50 Hz)
}

void mover_servo_grados(uint16_t angulo) {
	// Convierte el angulo (0 a 180) en OCR1A (1000 a 5000)
	// 0   -> 1000 (0,5 ms)
	// 90  -> 3000 (1,5 ms)
	// 180 -> 5000 (2,5 ms)
	if (angulo > 180) {
		angulo = 180;
	}
	OCR1A = 1000 + ((uint32_t)angulo * 4000) / 180;
}

// Pinza

static uint8_t ang_actual	= PINZA_ANG_ABIERTA;
static uint8_t ang_objetivo	= PINZA_ANG_ABIERTA;

// Copia del angulo en RAM que el arranque no borra (.noinit).
// Sobrevive a un reinicio por watchdog. Se guarda junto a un numero
// magico: si al arrancar no coinciden, el dato no es confiable
#define PINZA_BASURA  0xA55Au
static uint16_t ang_basura    __attribute__((section(".noinit")));
static uint8_t  ang_guardado __attribute__((section(".noinit")));

static void guardar_angulo(void) {
	ang_guardado = ang_actual;
	ang_basura    = PINZA_BASURA;
}

static bool angulo_guardado_valido(void) {
	uint8_t lo = (PINZA_ANG_ABIERTA < PINZA_ANG_CERRADA) ? PINZA_ANG_ABIERTA : PINZA_ANG_CERRADA;
	uint8_t hi = (PINZA_ANG_ABIERTA < PINZA_ANG_CERRADA) ? PINZA_ANG_CERRADA : PINZA_ANG_ABIERTA;
	return ang_basura == PINZA_BASURA && ang_guardado >= lo && ang_guardado <= hi;
}

void pinza_init(bool conservar) {
	if (conservar && angulo_guardado_valido()) {
		ang_actual = ang_guardado;          // la pinza sigue donde estaba
	} else {
		ang_actual = PINZA_ANG_ABIERTA;     // arranque de cero
	}
	ang_objetivo = ang_actual;
	guardar_angulo();
	mover_servo_grados(ang_actual);
}


void pinza_objetivo_pct(uint8_t pct) {
	if (pct > 100) {
		pct = 100;
	}
	int16_t recorrido = (int16_t)PINZA_ANG_CERRADA - (int16_t)PINZA_ANG_ABIERTA;
	ang_objetivo = (uint8_t)((int16_t)PINZA_ANG_ABIERTA + (recorrido * (int16_t)pct) / 100);
}

// Rampa no bloqueante: un salto brusco golpea la pieza y genera picos de
// corriente. Se llama cada 20 ms (un periodo del servo) y vuelve enseguida.
void pinza_tarea_20ms(void) {
	if (ang_actual == ang_objetivo) {
		return;
	}
	if (ang_actual < ang_objetivo) {
		uint8_t falta = ang_objetivo - ang_actual;
		ang_actual += (falta < PINZA_PASO_GRADOS) ? falta : PINZA_PASO_GRADOS;
	} else {
		uint8_t falta = ang_actual - ang_objetivo;
		ang_actual -= (falta < PINZA_PASO_GRADOS) ? falta : PINZA_PASO_GRADOS;
	}
	mover_servo_grados(ang_actual);
	guardar_angulo();
}
