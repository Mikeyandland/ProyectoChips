/*
 * ds18b20.h — Sensor temperatura DS18B20 sobre 1-Wire
 */
#ifndef DS18B20_H
#define DS18B20_H

#include "config.h"

#define DS_CMD_CONVERT_T    0x44
#define DS_CMD_READ_SCRATCH 0xBE

// Lanza conversion en TODOS los sensores (Skip ROM). NO espera.
// Tras llamar, esperar 750 ms antes de leer. Devuelve 1 si hubo presencia.
uint8_t ds18b20_convertir_todos(void);

// Lee un sensor por su ROM. *out en grados C. Devuelve 1 si valor valido.
uint8_t ds18b20_leer(uint8_t addr[8], float *out);

#endif /* DS18B20_H */
