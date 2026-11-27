#include "bateria.h"
#include "adc.h"

uint8_t bateria_leer_dv(void) {
	uint16_t suma = 0;
	for (uint8_t i = 0; i < 4; i++) {
		suma += adc_read(BAT_CANAL_ADC);
	}
	uint16_t cuentas = suma >> 2;   // promedio de 4 sin dividir

	// Vbat = ADC * (5 / 1024) * (14,7 / 4,7) = ADC * 0,1527 dV
	// Con ADC = 550 da 83 dV (se trunca).
	uint32_t dv = ((uint32_t)cuentas * BAT_K_DV) / 10000UL;
	if (dv > 255) {
		dv = 255;
	}
	return (uint8_t)dv;
}
