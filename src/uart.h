/*
 * uart.h — UART 9600 8N1 (camino Bluetooth HC-05)
 *
 * uartEnviarStr_P espera cadenas en FLASH: usar siempre PSTR("...").
 */
#ifndef UART_H
#define UART_H

#include "config.h"

void    uartInit(void);
char    uartLeer(void);
uint8_t uartDisponible(void);                // 1 si hay byte en buffer RX
void    uartEnviarChar(char c);
void    uartEnviarStr_P(const char *s);      // cadena en FLASH (PSTR)
void    uartEnviarUInt(uint32_t n);
void    uartEnviarFloat(float f, uint8_t dec);
float   uartParseFloat(void);

#endif /* UART_H */
