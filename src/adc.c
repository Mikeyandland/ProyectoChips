/*
 * adc.c — Conversion continua ADC0, promedio movil de 8
 */
#include "adc.h"
#include <avr/interrupt.h>

volatile uint16_t promedioADC = 0;

static volatile uint8_t  contADC        = 0;
static volatile uint16_t promediandoADC = 0;

void adcInit(void) {
    ADMUX  = 0b01100000;   // AVCC ref, ADLAR=1, canal 0 (PA0)
    ADCSRA = 0b11001111;   // ADEN, ADSC, ADIE, prescaler 128
}

ISR(ADC_vect) {
    contADC++;
    promediandoADC += ADCH;          // [FIX 4] acumulador uint16_t
    if (contADC == 8) {
        contADC        = 0;
        promedioADC    = promediandoADC / 8;
        promediandoADC = 0;
    }
    ADCSRA |= (1<<ADSC);             // siguiente conversion
}
