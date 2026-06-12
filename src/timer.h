/*
 * timer.h — Timer2 tick de 1 ms + base de tiempo
 *
 * Timer1 reservado para PWM de bombas (ver bombas.h).
 */
#ifndef TIMER_H
#define TIMER_H

#include "config.h"

extern volatile uint32_t tick_ms;

void     timerTickInit(void);            // configura Timer2 CTC @ 1 ms
void     interrupcionesInit(void);       // habilita IRQ Timer2 Compare
uint32_t millis_raw(void);              // lectura atomica de tick_ms

#endif /* TIMER_H */
