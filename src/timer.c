/*
 * timer.c — Timer2 CTC, tick de 1 ms
 *
 * Timer1 liberado para uso exclusivo de PWM de bombas (bombas.c).
 * Matematica identica al anterior: 8 MHz / 64 / 125 = 1 kHz → 1 ms
 */
#include "timer.h"
#include <avr/interrupt.h>

volatile uint32_t tick_ms = 0;

void timerTickInit(void) {
    TCNT2  = 0;
    OCR2   = 124;                         // 8 MHz / 64 / (124+1) = 1 kHz → 1 ms
    TCCR2  = (1<<WGM21) | (1<<CS22);     // CTC, prescaler 64
}

ISR(TIMER2_COMP_vect) {
    tick_ms++;
}

void interrupcionesInit(void) {
    TIMSK |= (1<<OCIE2);                  // Timer2 Compare Match
}

uint32_t millis_raw(void) {
    uint32_t t;
    uint8_t sreg = SREG;
    cli();
    t = tick_ms;
    SREG = sreg;
    return t;
}
