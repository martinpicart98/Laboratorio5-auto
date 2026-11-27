#ifndef BATERIA_H
#define BATERIA_H

#include <stdint.h>

// Tension de la bateria en decivoltios (84 = 8,4 V), promedio de 4 lecturas.
uint8_t bateria_leer_dv(void);

#endif
