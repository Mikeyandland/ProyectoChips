/*
 * ds18b20.c — Capa sensor sobre onewire
 */
#include "ds18b20.h"
#include "onewire.h"

// [FIX 5] Conversion simultanea con Skip ROM (una sola espera externa de 750 ms)
uint8_t ds18b20_convertir_todos(void) {
    if (!ow_reset()) return 0;
    ow_write_byte(OW_CMD_SKIP_ROM);
    ow_write_byte(DS_CMD_CONVERT_T);
    return 1;
}

uint8_t ds18b20_leer(uint8_t addr[8], float *out) {
    if (!ow_reset()) return 0;
    ow_write_rom(addr);
    ow_write_byte(DS_CMD_READ_SCRATCH); // lo guarda en algo llamado el ScratchPad

    uint8_t byte0 = ow_read_byte();
    uint8_t byte1 = ow_read_byte(); //. guarda los 2 bytes que da el sensor

    int16_t raw = ((int16_t)byte1 << 8) | byte0; // junta estos 2 bytes en una variable de 16 bits.
    float t = raw / 16.0f; //los ultimos 4 bits son fracciones, dividir entre 16 == shiftear 4 bits a la derecha. Esto te deja con el valor de temperatura mas real

    if (t < -55.0f || t > 125.0f) return 0; // si la temperatura es un valor real:
    *out = t;
    return 1;
}

// Funcionamiento 

// convertir_todos()
//     ↓
// esperar 750 ms   ← lo hace quien llama, no el driver
//     ↓
// leer(addr_sensor1, &temp1)
// leer(addr_sensor2, &temp2)
//     ↓
// usar temp1, temp2...