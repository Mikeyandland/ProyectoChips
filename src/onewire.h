/*
 * onewire.h — Protocolo 1-Wire bit-bang (DS18B20 en PD6)
 */
#ifndef ONEWIRE_H
#define ONEWIRE_H

#include "config.h"

// Comandos ROM 1-Wire
#define OW_CMD_SEARCH_ROM   0xF0
#define OW_CMD_MATCH_ROM    0x55
#define OW_CMD_SKIP_ROM     0xCC

void    onewireInit(void);              // prepara puerto, lo pone en pull up (SACA 1)
uint8_t ow_reset(void);                 // busca slaves (regresa 1 si encuentra, 0 si no)
void    ow_write_bit(uint8_t bit);      // escribe 1 bit (juega con la duracion de mandar 1, saca 1 o 0)
uint8_t ow_read_bit(void);              // saca 1, el esclavo lo jala a 0 si quiere 0, si no lo deja en 1
void    ow_write_byte(uint8_t byte);    // llama writeBit 8 veces (shiftea un byte para mandar el LSB)
uint8_t ow_read_byte(void);             // llama readBit 8 veces (shiftea para leer el LSB primero)
void    ow_write_rom(uint8_t addr[8]);                       // envia comando MATCH ROM y el ID de 8 bytes del esclavo que debe leer. "busco a tal esclavo"
uint8_t ow_search(uint8_t *rom, uint8_t *last_discrepancy);  // 1=ROM hallada (revisa si hay esclavos), si sí va armando el ID bit a bit del de interes

#endif /* ONEWIRE_H */
