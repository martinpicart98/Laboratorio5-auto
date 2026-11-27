#ifndef PROTOCOLO_H
#define PROTOCOLO_H

#include <stdint.h>
#include <stdbool.h>

// App -> robot (ordenes):     [ 0xAA ][ CMD ][ D1 ][ D2 ][ CHK ]       CHK = CMD ^ D1 ^ D2
// Robot -> app (telemetria):  [ 0xBB ][ VBAT ][ EST ][ FLAGS ][ CHK ]  CHK = VBAT ^ EST ^ FLAGS

#define TRAMA_START         0xAA
#define TELEM_START         0xBB
#define TRAMA_TIMEOUT_MS    20UL    // una trama de 5 bytes tarda ~5,2 ms a 9600 baud

// Comandos
#define CMD_MOVER       0x01 // D1 = v + 100, D2 = w + 100 (0..200)
#define CMD_PINZA       0x02 // D1 = 0 abrir, 1 cerrar
#define CMD_MODO        0x03 // D1 = 0 lento, 1 rapido
#define CMD_SUJECION    0x04 // D1 = 0..100 % de cierre

// Motivos por los que se descarta una trama (para el contador de errores)
#define ERR_CHECKSUM    1
#define ERR_DESCONOCIDO 2
#define ERR_DATO        3
#define ERR_INCOMPLETA  5 // se corto la trama (timeout)

typedef struct {
    uint8_t comando;
    uint8_t dato1;
    uint8_t dato2;
    uint8_t checksum;
    bool    valida;
    uint8_t error;      // ERR_X cuando valida == false
} TramaBT_t;

bool protocolo_procesar_byte(char byte_recibido, uint32_t ahora_ms, TramaBT_t *trama_out);
bool protocolo_verificar_timeout(uint32_t ahora_ms);
void protocolo_reiniciar(void);
void protocolo_contar_error(void);
uint16_t protocolo_errores(void);
void protocolo_enviar_telemetria(uint8_t vbat_dv, uint8_t estado, uint8_t flags);

#endif
