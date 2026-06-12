/*
 * bombas.h — Bombas de agua: PWM via Timer1 Modo 14 (Fast PWM, TOP=ICR1)
 *
 *   OC1A (PD5) → Bomba 1, puente H
 *   OC1B (PD4) → Bomba 2, MOSFET
 *
 * Frecuencia: 8 MHz / 1 / (1+799) = 10 kHz
 * Resolucion: ICR1_TOP = 799 pasos (0 = stop, 799 = 100 %)
 *
 * Prerequisito: Timer1 NO debe estar inicializado por nadie mas (tick → Timer2).
 */
#ifndef BOMBAS_H
#define BOMBAS_H

#include "config.h"

void    bombas_init(void);

// duty: 0..100 (porcentaje). Fuera de rango se recorta.
void    bomba1_pwm(uint8_t duty);   // puente H (bomba GRANDE) (OC1A, PD5)
void    bomba2_pwm(uint8_t duty);   // MOSFET (bomba CHIQUITA)    (OC1B, PD4)
void    bombas_stop(void);          // ambas a 0 %


#endif /* BOMBAS_H */
