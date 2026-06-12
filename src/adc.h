/*
 * adc.h — ADC0 (PA0) con promedio de 8 muestras por IRQ
 */
#ifndef ADC_H
#define ADC_H

#include "config.h"

extern volatile uint16_t promedioADC;   // promedio (0..255, ADLAR)

void adcInit(void);

#endif /* ADC_H */
