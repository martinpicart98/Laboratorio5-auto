#ifndef ROBOT_H
#define ROBOT_H

#include <stdint.h>
#include <stdbool.h>
#include "protocolo.h"

// Estados del robot. El numero viaja en la telemetria (byte EST)
// y la app lo usa tal cual: no cambiar el orden.
typedef enum {
	EST_INICIO			= 0,
	EST_ESPERA_ENLACE	= 1,
	EST_MANUAL			= 2,
	EST_FAILSAFE		= 3,
	EST_BATERIA_BAJA	= 4
} EstadoRobot_t;

// reinicio_wdt: el ultimo reinicio fue por wdt (viaja en el bit 3 de FLAGS)
void robot_init(bool reinicio_wdt);

// Guarda la orden de una trama valida. No mueve motores: eso lo hace la FSM.
void robot_ejecutar(const TramaBT_t *t, uint32_t ahora_ms);

void robot_tarea_10ms(uint32_t ahora_ms);	// FSM + motores + LED
void robot_tarea_200ms(void);				// bateria + telemetria

EstadoRobot_t robot_estado(void);

#endif
