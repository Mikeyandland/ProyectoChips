/*
 * onewire.c — 1-Wire bit-bang en PD6
 */
#include "onewire.h"
#include <util/delay.h>
#include <avr/interrupt.h>   // cli/sei para proteger el timing de bit

#define OW_DDR   DDRD
#define OW_PORT  PORTD
#define OW_PIN   PIND
#define OW_BIT   PD6

#define OW_LOW()     do { OW_DDR |=  (1<<OW_BIT); OW_PORT &= ~(1<<OW_BIT); } while(0)
#define OW_RELEASE() do { OW_DDR &= ~(1<<OW_BIT); OW_PORT &= ~(1<<OW_BIT); } while(0)
#define OW_READ()    ((OW_PIN >> OW_BIT) & 1)

void onewireInit(void) {
    OW_RELEASE();
}

uint8_t ow_reset(void) {
    uint8_t presence;
    uint8_t sreg = SREG;
    cli();                       // ventana critica: pulso + muestreo de presencia
    OW_LOW();
    _delay_us(480);
    OW_RELEASE();
    _delay_us(70);
    presence = !OW_READ();
    SREG = sreg;                 // restaura interrupciones
    _delay_us(410);              // recuperacion (no critico)
    return presence;
}

void ow_write_bit(uint8_t bit) {
    uint8_t sreg = SREG;
    cli();
    OW_LOW();
    if (bit) { _delay_us(6); OW_RELEASE(); _delay_us(64); }
    else     { _delay_us(60); OW_RELEASE(); _delay_us(10); }
    SREG = sreg;
}

uint8_t ow_read_bit(void) {
    uint8_t bit;
    uint8_t sreg = SREG;
    cli();                       // ventana critica: generar slot + muestrear
    OW_LOW();
    _delay_us(6);
    OW_RELEASE();
    _delay_us(9);
    bit = OW_READ();
    SREG = sreg;                 // restaura interrupciones
    _delay_us(55);               // resto del slot (no critico)
    return bit;
}

void ow_write_byte(uint8_t byte) {
    for (uint8_t i = 0; i < 8; i++) {
        ow_write_bit(byte & 1);
        byte >>= 1;
    }
}

uint8_t ow_read_byte(void) {
    uint8_t val = 0;
    for (uint8_t i = 0; i < 8; i++) {
        val >>= 1;
        if (ow_read_bit()) val |= 0x80;
    }
    return val;
}

void ow_write_rom(uint8_t addr[8]) {
    ow_write_byte(OW_CMD_MATCH_ROM);
    for (uint8_t i = 0; i < 8; i++) ow_write_byte(addr[i]);
}

uint8_t ow_search(uint8_t *rom, uint8_t *last_discrepancy) {
    if (!ow_reset()) return 0;
    ow_write_byte(OW_CMD_SEARCH_ROM);

    uint8_t last_zero = 0;
    for (uint8_t i = 1; i <= 64; i++) {
        uint8_t bit      = ow_read_bit();
        uint8_t bit_cmp  = ow_read_bit();
        uint8_t byte_idx = (i - 1) / 8;
        uint8_t bit_mask = 1 << ((i - 1) % 8);

        if (bit == 1 && bit_cmp == 1) return 0;

        uint8_t search_dir;
        if (bit != bit_cmp) {
            search_dir = bit;
        } else {
            if (i < *last_discrepancy)
                search_dir = (rom[byte_idx] & bit_mask) ? 1 : 0;
            else if (i == *last_discrepancy)
                search_dir = 1;
            else {
                search_dir = 0;
                last_zero = i;
            }
        }

        if (search_dir) rom[byte_idx] |=  bit_mask;
        else            rom[byte_idx] &= ~bit_mask;

        ow_write_bit(search_dir);
    }
    *last_discrepancy = last_zero;
    return 1;
}