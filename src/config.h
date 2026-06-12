/*
 * config.h — Constantes y parametros del Proyecto Planetado
 */
#ifndef CONFIG_H
#define CONFIG_H

#ifndef F_CPU
  #define F_CPU 8000000UL
#endif

#include <avr/io.h>
#include <stdint.h>

// ── M1 (refrigeracion) ──
#define TEMP_ABRE_VALVULA    20.0f
#define TEMP_CIERRA_VALVULA  18.0f
#define MIN_OFF_MS           180000UL
#define NUM_SENSORES_TEMP    2

// ── M4 (aire) ──
#define PRESION_MAX_SEG      10.0f
#define PRESION_MIN_OBJ       1.0f
#define PRESION_MAX_OBJ       9.0f
#define ZONA_MUERTA           0.40f
#define MARGEN_DESFOGUE       0.80f
#define PWM_MIN_ARRANQUE      80
#define PWM_MAX               200
#define KP_PWM               18.0f

#endif /* CONFIG_H */
