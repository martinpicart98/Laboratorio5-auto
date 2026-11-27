#include <avr/io.h>
#include "robot.h"
#include "motores.h"
#include "servo.h"
#include "bateria.h"
#include "bateria.c"
#include "protocolo.h"

// Estado

static EstadoRobot_t estado = EST_INICIO;


static int8_t	v_cmd = 0;
static int8_t	w_cmd = 0;
static bool		lento = false;

static uint32_t	ultima_trama_ms = 0;
static bool		hubo_trama = false;

// Bateria
static uint8_t	vbat_dv = 0;
static bool		bateria_baja = false;
static uint8_t	cuenta_baja = 0;
static uint8_t	cuenta_ok = 0;

// Banderas de telemetria
static bool	hubo_failsafe	= false;  // desde el ultimo envio
static bool	reset_watchdog	= false;

// LED
static uint8_t led_tick = 0;

static void led(bool on) {
	if (on) {
		LED_PORT |= (1 << LED_BIT);
	} else {
		LED_PORT &= ~(1 << LED_BIT);
	}
}

// Patrones: fijo, lento, apagado, rapido, doble destello
static void led_tarea(void) {
	led_tick = (uint8_t)((led_tick + 1) % 100);
	switch (estado) {
		case EST_INICIO:
			led(true);
			break;
		case EST_ESPERA_ENLACE:
			led(led_tick < 50);
			break;
		case EST_MANUAL:
			led(false);
			break;
		case EST_FAILSAFE:
			led((led_tick % 20) < 10);
			break;
		case EST_BATERIA_BAJA:
			led(led_tick < 10 || (led_tick >= 20 && led_tick < 30));
			break;
	}
}

// Ordenes

void robot_init(bool reinicio_wdt) {
	LED_DDR |= (1 << LED_BIT);
	estado = EST_INICIO;
	reset_watchdog = reinicio_wdt;
	led(true);
}

void robot_ejecutar(const TramaBT_t *t, uint32_t ahora_ms) {
	switch (t->comando) {
		case CMD_MOVER:
			if (t->dato1 > 200 || t->dato2 > 200) {
				protocolo_contar_error();
				return;
			}
			v_cmd = (int8_t)((int16_t)t->dato1 - 100);
			w_cmd = (int8_t)((int16_t)t->dato2 - 100);
			break;

		case CMD_PINZA:
			// La pinza se mueve en cualquier estado: si el robot esta en
			// FAILSAFE la orden no llega igual (no hay enlace).
			pinza_objetivo_pct(t->dato1 ? 100 : 0);
			break;

		case CMD_MODO:
			lento = (t->dato1 == 0);
			break;

		case CMD_SUJECION:
			if (t->dato1 > 100) {
				protocolo_contar_error();
				return;
			}
			pinza_objetivo_pct(t->dato1);
			break;

		default:
			protocolo_contar_error();
			return;
	}

	// Cualquier trama valida mantiene vivo el enlace
	ultima_trama_ms = ahora_ms;
	hubo_trama = true;
}

// Movimiento

// De -100 - +100 (app) a -255 - +255 (motores), con zona muerta y modo lento
static int16_t escalar(int8_t x, bool modo_lento) {
	if (x > -ZONA_MUERTA && x < ZONA_MUERTA) {
		return 0;
	}
	int16_t y = (int16_t)(((int16_t)x * 255) / 100);
	if (modo_lento) {
		y /= DIVISOR_LENTO;
	}
	return y;
}

static void mover_segun_app(bool forzar_lento) {
	bool modo_lento = lento || forzar_lento;
	manejar(escalar(v_cmd, modo_lento), escalar(w_cmd, modo_lento));
}

static void entrar_failsafe(void) {
	motores_parar();
	v_cmd = 0;	// al volver el enlace no retomar la ultima orden vieja
	w_cmd = 0;
	hubo_failsafe = true;
	estado = EST_FAILSAFE;
	// La pinza no se abre
}

void robot_tarea_10ms(uint32_t ahora_ms) {
	bool enlace = hubo_trama && (uint32_t)(ahora_ms - ultima_trama_ms) <= FAILSAFE_MS;

	switch (estado) {
		case EST_INICIO:
			// Los perifericos ya se configuraron en main: sale enseguida
			motores_parar();
			estado = EST_ESPERA_ENLACE;
			break;

		case EST_ESPERA_ENLACE:
			motores_parar();
			if (enlace) {
				estado = bateria_baja ? EST_BATERIA_BAJA : EST_MANUAL;
			}
			break;

		case EST_MANUAL:
			if (!enlace) {
				entrar_failsafe();
			} else if (bateria_baja) {
				estado = EST_BATERIA_BAJA;
				mover_segun_app(true);
			} else {
				mover_segun_app(false);
			}
			break;

		case EST_FAILSAFE:
			motores_parar();
			if (enlace) {
				estado = bateria_baja ? EST_BATERIA_BAJA : EST_MANUAL;
			}
			break;

		case EST_BATERIA_BAJA:
			if (!enlace) {
				entrar_failsafe();
			} else if (!bateria_baja) {
				estado = EST_MANUAL;
				mover_segun_app(false);
			} else {
				mover_segun_app(true); // solo modo lento
			}
			break;
	}

	led_tarea();
}

//   Bateria y telemetria

// con los motores tirando, la tension baja unos y vuelve.
// Hace falta que este baja (o recuperada) varias lecturas seguidas.
static void actualizar_bateria(uint8_t dv) {
	vbat_dv = dv;
	if (!bateria_baja) {
		cuenta_baja = (dv < BAT_UMBRAL_DV) ? (uint8_t)(cuenta_baja + 1) : 0;
		if (cuenta_baja >= BAT_CONFIRMACIONES) {
			bateria_baja = true;
			cuenta_ok = 0;
		}
	} else {
		cuenta_ok = (dv >= BAT_RECUPERA_DV) ? (uint8_t)(cuenta_ok + 1) : 0;
		if (cuenta_ok >= BAT_CONFIRMACIONES) {
			bateria_baja = false;
			cuenta_baja = 0;
		}
	}
}

void robot_tarea_200ms(void) {
	actualizar_bateria(bateria_leer_dv());

	// FLAGS: 
	// bit0 sin uso (siempre 0)
	// bit1 bateria baja,
	// bit2 hubo failsafe desde el ultimo envio
	// bit3 el ultimo reinicio fue por wdt

	uint8_t flags = (uint8_t)(((bateria_baja ? 1 : 0) << 1) | ((hubo_failsafe ? 1 : 0) << 2) | ((reset_watchdog ? 1 : 0) << 3));
	protocolo_enviar_telemetria(vbat_dv, (uint8_t)estado, flags);
	hubo_failsafe = false;
}

EstadoRobot_t robot_estado(void) {
	return estado;
}
