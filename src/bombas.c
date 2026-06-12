/*
 * bombas.c — PWM de bombas de agua via Timer1 Modo 14 (Fast PWM, TOP=ICR1)
 *
 *   OC1A = PD5 → Bomba 1 (puente H)
 *   OC1B = PD4 → Bomba 2 (MOSFET)
 *
 *   f_PWM = F_CPU / (prescaler * (ICR1+1))
 *         = 8 000 000 / (1 * 800) = 10 kHz
 *
 * TCCR1A = COM1A1 | COM1B1 | WGM11  = 0b10100010
 *            ^non-inv A  ^non-inv B   ^Modo14 lo
 * TCCR1B = WGM13 | WGM12 | CS10     = 0b00011001
 *            ^Modo14 hi               ^prescaler 1
 *
 * duty 0   → OCR1x = 0   → salida LOW constante (bomba parada)
 * duty 100 → OCR1x = 799 → salida HIGH constante (velocidad maxima)
 */
#include "bombas.h"

#define ICR1_TOP  799U

static uint16_t duty_to_ocr(uint8_t duty) {
    if (duty == 0)   return 0U;
    if (duty >= 100) return ICR1_TOP;
    return (uint16_t)((uint32_t)duty * ICR1_TOP / 100U);
}

void bombas_init(void) {
    // Nivel seguro ANTES de habilitar salidas (evita arranque accidental)
    PORTD &= ~((1<<PD4) | (1<<PD5));
    DDRD  |=  (1<<PD4) | (1<<PD5);      // OC1B, OC1A como salidas

    // Detener timer antes de reconfigurar
    TCCR1A = 0;
    TCCR1B = 0;

    OCR1A  = 0;
    OCR1B  = 0;
    ICR1   = ICR1_TOP;

    // Modo 14: Fast PWM TOP=ICR1, salida non-inverting en A y B
    TCCR1A = (1<<COM1A1) | (1<<COM1B1) | (1<<WGM11);  // 0xA2
    TCCR1B = (1<<WGM13)  | (1<<WGM12)  | (1<<CS10);   // 0x19
    // Timer1 arranca aqui. Sin OCIE — el hardware maneja el PWM solo.
}

void bomba1_pwm(uint8_t duty) {
    OCR1A = duty_to_ocr(duty);
}

void bomba2_pwm(uint8_t duty) {
    OCR1B = duty_to_ocr(duty);
}

void bombas_stop(void) {
    OCR1A = 0;
    OCR1B = 0;
}
