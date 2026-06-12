/*
 * uart.c — UART por interrupcion RX, buffer circular. Salida = HC-05.
 */
#include "uart.h"
#include "timer.h"            // millis_raw() para timeout de uartParseFloat
#include <avr/interrupt.h>
#include <avr/pgmspace.h>

#define UART_BUF_SIZE 32

static volatile char    uart_buf[UART_BUF_SIZE];
static volatile uint8_t uart_head      = 0;
static volatile uint8_t uart_tail      = 0;
static volatile uint8_t cmd_disponible = 0;

void uartInit(void) {
    // [FIX 2] UBRRH antes de UCSRC (comparten direccion via URSEL).
    UBRRH = 0;
    UBRRL = 51;            // 9600 baud @ 8 MHz
    UCSRC = 0b10000110;    // URSEL=1, sin paridad, 1 stop, 8 bits
    UCSRB = 0b10011000;    // RXCIE, RXEN, TXEN
}

ISR(USART_RXC_vect) {
    char c = UDR;
    if (c == '\n' || c == '\r') return;
    uint8_t next = (uart_head + 1) % UART_BUF_SIZE;
    if (next != uart_tail) {
        uart_buf[uart_head] = c;
        uart_head = next;
        cmd_disponible = 1;
    }
}

uint8_t uartDisponible(void) {
    return cmd_disponible;
}

char uartLeer(void) {
    if (uart_tail == uart_head) return 0;
    char c = uart_buf[uart_tail];
    uart_tail = (uart_tail + 1) % UART_BUF_SIZE;
    if (uart_tail == uart_head) cmd_disponible = 0;
    return c;
}

void uartEnviarChar(char c) {
    while (!(UCSRA & (1<<UDRE)));
    UDR = c;
}

void uartEnviarStr_P(const char *s) {       // lee cadena desde FLASH
    char c;
    while ((c = pgm_read_byte(s++))) uartEnviarChar(c);
}

void uartEnviarUInt(uint32_t n) {
    if (n == 0) { uartEnviarChar('0'); return; }
    char buf[11]; int8_t i = 0;
    while (n) { buf[i++] = '0' + (n % 10); n /= 10; }
    while (i--) uartEnviarChar(buf[i]);
}

void uartEnviarFloat(float f, uint8_t dec) {
    if (f < 0) { uartEnviarChar('-'); f = -f; }
    uartEnviarUInt((uint32_t)f);
    uartEnviarChar('.');
    for (uint8_t i = 0; i < dec; i++) {
        f -= (uint32_t)f;
        f *= 10;
        uartEnviarChar('0' + (uint8_t)f);
    }
}

float uartParseFloat(void) {
    uint32_t t0 = millis_raw();
    char buf[10]; uint8_t n = 0;
    while (millis_raw() - t0 < 100 && n < 9) {
        if (cmd_disponible) {
            char c = uartLeer();
            if ((c >= '0' && c <= '9') || c == '.') buf[n++] = c;
            else break;
        }
    }
    buf[n] = '\0';
    if (n == 0) return 0.0f;
    float result = 0.0f; uint8_t in_dec = 0; float dec_mul = 0.1f;
    for (uint8_t i = 0; i < n; i++) {
        if (buf[i] == '.') { in_dec = 1; continue; }
        if (!in_dec) result = result * 10 + (buf[i] - '0');
        else { result += (buf[i] - '0') * dec_mul; dec_mul *= 0.1f; }
    }
    return result;
}
