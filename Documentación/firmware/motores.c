#include <avr/io.h>
#include "motores.h"

// Convierte 0-255 en PWM real, arrancando en PWM_ARRANQUE:
// debajo de ese valor el motor solo zumba.
static uint8_t escalar_pwm(uint16_t mag) {
	if (mag == 0) {
		return 0;
	}
	if (mag > 255) {
		mag = 255;
	}
	return (uint8_t)(PWM_ARRANQUE + ((uint16_t)(255 - PWM_ARRANQUE) * mag) / 255);
}

// En Fast PWM, OCR = 0 todavia deja un pulso de 1 ciclo. Para apagar del todo
// se desconecta la salida del timer y el pin queda en 0.
static void pwm_izq(uint8_t valor) {
	if (valor == 0) {
		TCCR0A &= ~(1 << COM0A1);
		PORTD  &= ~(1 << PD6);
	} else {
		OCR0A   = valor;
		TCCR0A |= (1 << COM0A1);
	}
}

static void pwm_der(uint8_t valor) {
	if (valor == 0) {
		TCCR0A &= ~(1 << COM0B1);
		PORTD  &= ~(1 << PD5);
	} else {
		OCR0B   = valor;
		TCCR0A |= (1 << COM0B1);
	}
}

void motores_init(void) {
	DDRD |= (1 << PD6) | (1 << PD5);
	MI_IN1_DDR |= (1 << MI_IN1_BIT);
	MI_IN2_DDR |= (1 << MI_IN2_BIT);
	MD_IN3_DDR |= (1 << MD_IN3_BIT);
	MD_IN4_DDR |= (1 << MD_IN4_BIT);

	// Fast PWM 8 bits (WGM01 | WGM00), salidas desconectadas hasta que haya valor
	TCCR0A = (1 << WGM01) | (1 << WGM00);
	// Prescaler 64: 16 MHz / (64 * 256) = 976,6 Hz
	TCCR0B = (1 << CS01) | (1 << CS00);
	motores_parar();
}

// IN1=1 IN2=0 avanza, 0-1 retrocede, 0-0 frena (ENA alto) o libre (ENA bajo)
static void motor_izq(int16_t vel) {

	if (vel > 0) {
		MI_IN1_PORT |=  (1 << MI_IN1_BIT);
		MI_IN2_PORT &= ~(1 << MI_IN2_BIT);
		pwm_izq(escalar_pwm((uint16_t)vel));
	} else if (vel < 0) {
		MI_IN1_PORT &= ~(1 << MI_IN1_BIT);
		MI_IN2_PORT |=  (1 << MI_IN2_BIT);
		pwm_izq(escalar_pwm((uint16_t)(-vel)));
	} else {
		MI_IN1_PORT &= ~(1 << MI_IN1_BIT);
		MI_IN2_PORT &= ~(1 << MI_IN2_BIT);
		pwm_izq(FRENO_ACTIVO ? 255 : 0);
	}
}

static void motor_der(int16_t vel) {

	if (vel > 0) {
		MD_IN3_PORT |=  (1 << MD_IN3_BIT);
		MD_IN4_PORT &= ~(1 << MD_IN4_BIT);
		pwm_der(escalar_pwm((uint16_t)vel));
	} else if (vel < 0) {
		MD_IN3_PORT &= ~(1 << MD_IN3_BIT);
		MD_IN4_PORT |=  (1 << MD_IN4_BIT);
		pwm_der(escalar_pwm((uint16_t)(-vel)));
	} else {
		MD_IN3_PORT &= ~(1 << MD_IN3_BIT);
		MD_IN4_PORT &= ~(1 << MD_IN4_BIT);
		pwm_der(FRENO_ACTIVO ? 255 : 0);
	}
}

void motores_set(int16_t izq, int16_t der) {
	motor_izq(izq);
	motor_der(der);
}

void manejar(int16_t v, int16_t w) {
	int16_t izq = v + w; // como maximo +-510
	int16_t der = v - w;

	int16_t a = (izq < 0) ? -izq : izq;
	int16_t b = (der < 0) ? -der : der;
	int16_t m = (a > b) ? a : b;
	if (m > 255) {
		izq = (int16_t)(((int32_t)izq * 255) / m);
		der = (int16_t)(((int32_t)der * 255) / m);
	}
	motores_set(izq, der);
}

void motores_parar(void) {
	motores_set(0, 0);
}
