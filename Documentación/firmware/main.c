// =============================================================================
//   INICIO --> COMUNICACION --> CONTROL --> PINZA --> TELEMETRIA --> VIGILANCIA --+
//                   ^                                                             |
//                   +-------------------------------------------------------------+
//
//   INICIO        llama a configurar() y deja los motores en 0 (una sola vez)
//   COMUNICACION  vacia el buffer del Bluetooth y procesa las tramas
//   CONTROL       cada 10 ms:  maquina de estados del robot, motores y LED
//   PINZA         cada 20 ms:  rampa del servo
//   TELEMETRIA    cada 200 ms: bateria y trama 0xBB hacia la app
//   VIGILANCIA    reinicia el watchdog y cierra la vuelta
//
// =============================================================================


// Pinout
// USART0
// RXD	= PD0 (D0)
// TXD	= PD1 (D1)
// Timer0 | PWM motores
// OC0A	= PD6 (D6) izquierdo
// OC0B = PD5 (D5) derecho
// Timer1 | servo
// OC1A = PB1 (D9)
// Timer2 | tick de 1 ms (millis)
// ADC0 | bateria (divisor R1 = 10k / R2 = 5,1k)
// PC0 (A0)

// Direccion del puente H
#define MI_IN1_DDR	DDRD
#define MI_IN1_PORT	PORTD
#define MI_IN1_BIT	PD7 // D7
#define MI_IN2_DDR	DDRB
#define MI_IN2_PORT	PORTB
#define MI_IN2_BIT	PB0 // D8

#define MD_IN3_DDR	DDRD
#define MD_IN3_PORT	PORTD
#define MD_IN3_BIT	PD4 // D4
#define MD_IN4_DDR	DDRB
#define MD_IN4_PORT	PORTB
#define MD_IN4_BIT	PB2 // D10

// LED de estado
#define LED_DDR		DDRB
#define LED_PORT	PORTB
#define LED_BIT		PB5 // D13


// Driver L298N. Con velocidad 0:
// 1 = freno activo | 0 = rueda libre
#define FRENO_ACTIVO	1

// Manejo
#define FAILSAFE_MS		300	// frenar sin tramas validas
#define ZONA_MUERTA		5	// menor que esto cuenta como 0
#define PWM_ARRANQUE	60	// PWM minimo con el que arranca el motor
#define DIVISOR_LENTO	2 	// modo lento: divide la velocidad entre este valor

// Pinza
#define PINZA_ANG_ABIERTA	30
#define PINZA_ANG_CERRADA	120
#define PINZA_PASO_GRADOS	2 // movimiento en pasos para movimiento lento

// Bateria
#define BAT_CANAL_ADC		0
#define BAT_K_DV			1527UL  // dV = ADC * K / 10000.
#define BAT_UMBRAL_DV		66      // 6,6 V = 3,3 V * 2. BATERIA_BAJA
#define BAT_RECUPERA_DV		70      // vuelve a normal recien por encima de 7,0 V
#define BAT_CONFIRMACIONES	10      // lecturas seguidas (x 200 ms = 2 s) para cambiar

#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/atomic.h>
#include <stddef.h>
#include <stdbool.h>

#include "motores.h"
#include "servo.h"
#include "adc.h"
#include "bluetooth.h"
#include "protocolo.h"
#include "robot.h"

#include "motores.c"
#include "servo.c"
#include "adc.c"
#include "bluetooth.c"
#include "protocolo.c"
#include "robot.c"

// Estados
typedef void (*EstadoMain_t)(void);

static void est_inicio(void);
static void est_comunicacion(void);
static void est_control(void);
static void est_pinza(void);
static void est_telemetria(void);
static void est_vigilancia(void);

static EstadoMain_t estado_main = est_inicio;


static uint32_t ahora_ms; // se toma una vez por vuelta, en COMUNICACION
static uint32_t t10, t20, t200;
static TramaBT_t trama;

// Tiempo: Timer2 en CTC, una interrupcion cada 1 ms
static volatile uint32_t ms_contador = 0;

ISR(TIMER2_COMPA_vect) {
	ms_contador++;
}

static void tiempo_init(void) {
	// CTC (WGM21), prescaler 64 (CS22 en Timer2), TOP = OCR2A = 249
	// 16 MHz / 64 / 250 = 1000 Hz -> 1 ms
	TCCR2A = (1 << WGM21);
	TCCR2B = (1 << CS22);
	OCR2A  = 249;
	TIMSK2 = (1 << OCIE2A);
}

// Milisegundos desde el arranque. Da la vuelta a los 49,7 dias: usar siempre
// la resta sin signo (millis() - t) y no comparaciones directas.
static uint32_t millis(void) {
	uint32_t m;
	// ms_contador tiene 32 bits y el AVR lo lee de a 8: la lectura tiene que
	// ser atomica para que la ISR no la mezcle a mitad de camino.
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		m = ms_contador;
	}
	return m;
}

// MCUSR dice por que se reinicio. Se copia y se borra antes de main
uint8_t mcusr_copia __attribute__((section(".noinit")));
void leer_mcusr(void) __attribute__((naked, used, section(".init3")));
void leer_mcusr(void) {
	mcusr_copia = MCUSR;
	MCUSR = 0;
	wdt_disable();
}

static void configurar(void) {
	motores_init();
	servo_init();
	adc_init();
	tiempo_init();
	bluetooth_init();

	sei();
	wdt_enable(WDTO_250MS);
}

// Estados

static void est_inicio(void) {
	// Solo se distingue el reinicio por wdt
	bool reinicio_wdt = (mcusr_copia & (1 << WDRF)) != 0;

	configurar();
	robot_init(reinicio_wdt); // estado INICIO y pin del LED
	pinza_init(reinicio_wdt); // con wdt la pinza no suelta la pieza
	protocolo_reiniciar();

	uint32_t ttemp = millis();
	t10 = ttemp;
	t20 = ttemp;
	t200 = ttemp;

	estado_main = est_comunicacion;
}

// procesa el Bluetooth
static void est_comunicacion(void) {
	ahora_ms = millis();
	while (bluetooth_pendiente()) {
		if (protocolo_procesar_byte(bluetooth_receive(), ahora_ms, &trama) && trama.valida) {
			robot_ejecutar(&trama, ahora_ms);
		}
	}
	protocolo_verificar_timeout(ahora_ms);
	estado_main = est_control;
}

// t += periodo: mantiene el periodo promedio aunque una vuelta se atrase.

// CONTROL: cada 10 ms, maquina de estados del robot, motores y LED
static void est_control(void) {
	if ((uint32_t)(ahora_ms - t10) >= 10) {
		t10 += 10;
		robot_tarea_10ms(ahora_ms);
	}
	estado_main = est_pinza;
}

// PINZA: cada 20 ms, rampa del servo
static void est_pinza(void) {
	if ((uint32_t)(ahora_ms - t20) >= 20) {
		t20 += 20;
		pinza_tarea_20ms();
	}
	estado_main = est_telemetria;
}

// TELEMETRIA: cada 200 ms, bateria y trama 0xBB hacia la app
static void est_telemetria(void) {
	if ((uint32_t)(ahora_ms - t200) >= 200) {
		t200 += 200;
		robot_tarea_200ms();
	}
	estado_main = est_vigilancia;
}

// VIGILANCIA: reinicia el watchdog y cierra la vuelta
static void est_vigilancia(void) {
	wdt_reset();
	estado_main = est_comunicacion;
}

int main(void) {
	while (1) {
		if (estado_main == NULL) {
			estado_main = est_comunicacion;
		}
		estado_main();      // ejecutar el estado actual
	}
}
