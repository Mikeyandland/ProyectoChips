// CODIGO VIEJO, NO EL FINAL
















// ════════════════════════════════════════════════════
// Proyecto Planetado — main (LCD I2C + Bluetooth HC-05)
// ATmega16 @ 8 MHz — avr-gcc
//
// MODULOS (cada uno con su .h/.c, igual que I2C):
//   config.h              parametros
//   timer.c   timer.h     Timer2 1 ms, millis  (Timer1 liberado para bombas)
//   adc.c     adc.h       ADC0 promedio
//   uart.c    uart.h      UART / Bluetooth HC-05
//   lcd.c     lcd.h       LCD 16x2 PCF8574 (usa I2C_Master)
//   onewire.c onewire.h   protocolo 1-Wire
//   ds18b20.c ds18b20.h   sensor temperatura (usa onewire)
//   bombas.c  bombas.h    PWM bombas agua Timer1 Modo14 (OC1A=PD5, OC1B=PD4)
//   I2C_Master_C_file.c / .h   driver TWI
//   main.c                control, comandos, espejo LCD
//
// ════════════════════════════════════════════════════
//  CABLEADO
//   PB5 → Compresor             (HIGH=ON  / LOW=OFF)   [era PD4; PB5=MOSI/ISP]
//   PB6 → Valvula refrigerante  (LOW=ABRE / HIGH=CIERRA) [era PD5; PB6=MISO/ISP]
//         *** Desconectar circuito antes de reprogramar in-circuit ***
//   PD5 → Bomba 1 agua PWM (OC1A, puente H)
//   PD4 → Bomba 2 agua PWM (OC1B, MOSFET)
//   PD6 → DS18B20 (1-Wire)
//   PD7 → Valvula aire          (HIGH=ABRE / LOW=CIERRA)
//   PD2 → Flotador nivel (INPUT_PULLUP, HIGH=hay agua)
//   PB3 → Bomba aire PWM (OC0)
//   PA0 → MPX5010DP (ADC0)
//   PC0 → SCL  LCD I2C   |   PC1 → SDA  LCD I2C
//   PD0 ← HC-05 TXD      |   PD1 → divisor → HC-05 RXD
// ════════════════════════════════════════════════════

#define F_CPU 8000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <avr/pgmspace.h>

#include "config.h"
#include "timer.h"
#include "adc.h"
#include "uart.h"
#include "lcd.h"
#include "onewire.h"
#include "ds18b20.h"
#include "bombas.h"
#include "I2C_Master_H_file.h"

#define LCD_REFRESH_MS 1500UL

// ════════════════════════════════════════════════════
//  ESTADO DE APLICACION
// ════════════════════════════════════════════════════
// LCD
uint8_t  lcd_found  = 0;
uint8_t  lcd_screen = 0;

// DS18B20
uint8_t  direccion_temp[NUM_SENSORES_TEMP][8];
uint8_t  direcciones_fijadas                       = 0;
uint8_t  sensor_temp_ok[NUM_SENSORES_TEMP]         = {0, 0};
uint8_t  sensor_falla_reportada[NUM_SENSORES_TEMP] = {0, 0};
uint8_t  msg_buscando_enviado                      = 0;

// M1
uint8_t  compresor_on      = 0;
uint8_t  compresor_listo   = 1;
uint8_t  valvula_refrig_on = 1;   // 1 = abierta
float    temperatura[NUM_SENSORES_TEMP] = {-1.0f, -1.0f};
uint8_t  nivel_ok          = 1;
uint32_t t_apagado         = 0;

// M4
uint8_t  sesion_aire_on    = 0;
uint8_t  bomba_aire_on     = 0;
uint8_t  valvula_aire_on   = 0;
float    presion_actual    = 0.0f;
float    presion_objetivo  = 6.0f;
uint8_t  pwm_bomba_actual  = 0;


// ════════════════════════════════════════════════════
//  PROTOTIPOS
// ════════════════════════════════════════════════════
void emergencia_sobrepresion(void);
void apagar_todo_m1(void);
void apagar_bomba_aire(void);
void abrir_valvula_aire(void);
void cerrar_valvula_aire(void);
void encender_bomba_aire(uint8_t pwm);
void actualizar_lcd(void);


// ════════════════════════════════════════════════════
//  RELAYS Y PWM
// ════════════════════════════════════════════════════
// Compresor: HIGH=ON, LOW=OFF
void compresorOn(void)         { PORTB |=  (1<<PB5); compresor_on = 1; }
void compresorOff(void)        { PORTB &= ~(1<<PB5); compresor_on = 0; }

// Valvula refrig: LOW=ABRE, HIGH=CIERRA
void valvulaRefrigAbre(void)   { PORTB &= ~(1<<PB6); valvula_refrig_on = 1; }
void valvulaRefrigCierra(void) { PORTB |=  (1<<PB6); valvula_refrig_on = 0; }

// Valvula aire (M4): HIGH=ABRE, LOW=CIERRA
void valvulaAireAbre(void)     { PORTD |=  (1<<PD7); valvula_aire_on = 1; }
void valvulaAireCierra(void)   { PORTD &= ~(1<<PD7); valvula_aire_on = 0; }

void pwmBombaAire(uint8_t v)   { OCR0 = v; pwm_bomba_actual = v; }

void encender_bomba_aire(uint8_t pwm) { bomba_aire_on = 1; pwmBombaAire(pwm); }
void apagar_bomba_aire(void)          { bomba_aire_on = 0; pwmBombaAire(0); }

void abrir_valvula_aire(void) {
	if (!valvula_aire_on) {
		valvulaAireAbre();
		uartEnviarStr_P(PSTR(">> Valvula aire ABIERTA\r\n"));
	}
}
void cerrar_valvula_aire(void) { valvulaAireCierra(); }


// ════════════════════════════════════════════════════
//  PUERTOS / PWM INIT
// ════════════════════════════════════════════════════
void puertosInit(void) {
	// Niveles seguros ANTES de habilitar salidas (evita arranque accidental).
	// PD4/PD5 son OC1B/OC1A (PWM bombas) — configura bombas_init().
	// PB5=compresor OFF=LOW | PB6=refrig ABRE=LOW | PD7=aire CERRADA=LOW
	PORTB &= ~((1<<PB5)|(1<<PB6));
	PORTD &= ~(1<<PD7);
	DDRB  |=  (1<<PB3)|(1<<PB5)|(1<<PB6);  // OC0, compresor, valvula refrig
	DDRD  |=  (1<<PD7);                      // valvula aire
	DDRD  &= ~(1<<PD2);                      // flotador: entrada
	PORTD |=  (1<<PD2);                      // flotador: pull-up
}

void estadoSeguroInit(void) {
	compresorOff();
	valvulaRefrigAbre();
	valvulaAireCierra();
	pwmBombaAire(0);
}

// Bomba de aire
void pwmInit(void) {
	TCNT0 = 0;
	OCR0  = 0;
	TCCR0 = 0b01101011;   // Fast PWM, non-inverting, prescaler 64 → ~488 Hz
}


// ════════════════════════════════════════════════════
//  GATES DE TIEMPO (usan tick_ms de timer.h)
// ════════════════════════════════════════════════════
uint8_t millisAire(uint32_t ms) {
	static uint32_t last = 0;
	if (tick_ms - last >= ms) { last = tick_ms; return 1; }
	return 0;
}
uint8_t millisRefrig(uint32_t ms) {
	static uint32_t last = 0;
	if (tick_ms - last >= ms) { last = tick_ms; return 1; }
	return 0;
}
uint8_t millisLCD(uint32_t ms) {
	static uint32_t last = 0;
	if (tick_ms - last >= ms) { last = tick_ms; return 1; }
	return 0;
}


// ════════════════════════════════════════════════════
//  ESPEJO LCD (info antes solo serial). Sin snprintf.
// ════════════════════════════════════════════════════
static uint8_t buf_putc(char *b, uint8_t i, char c) {
	if (i < 16) b[i++] = c;
	return i;
}
static uint8_t buf_puts(char *b, uint8_t i, const char *s) {
	while (*s && i < 16) b[i++] = *s++;
	return i;
}
static uint8_t buf_putint(char *b, uint8_t i, int16_t v) {
	if (v < 0) { i = buf_putc(b, i, '-'); v = -v; }
	char t[6]; int8_t k = 0;
	if (v == 0) t[k++] = '0';
	while (v) { t[k++] = '0' + (v % 10); v /= 10; }
	while (k--) i = buf_putc(b, i, t[k]);
	return i;
}
static uint8_t buf_putfloat(char *b, uint8_t i, float f, uint8_t dec) {
	if (f < 0) { i = buf_putc(b, i, '-'); f = -f; }
	i = buf_putint(b, i, (int16_t)f);
	i = buf_putc(b, i, '.');
	for (uint8_t d = 0; d < dec; d++) {
		f -= (uint32_t)f;
		f *= 10;
		i = buf_putc(b, i, '0' + (uint8_t)f);
	}
	return i;
}

void actualizar_lcd(void) {
	if (!lcd_found) return;
	char l0[17], l1[17];
	uint8_t i;

	if (lcd_screen == 0) {
		i = buf_puts(l0, 0, "C:");
		i = buf_puts(l0, i, compresor_on ? "ON " : "OFF");
		i = buf_puts(l0, i, " T1:");
		if (temperatura[0] == -1.0f) i = buf_puts(l0, i, "--");
		else                         i = buf_putfloat(l0, i, temperatura[0], 1);
		l0[i] = '\0';

		i = buf_puts(l1, 0, "Vr:");
		i = buf_puts(l1, i, valvula_refrig_on ? "ABRE" : "CERR");
		i = buf_puts(l1, i, " Agua:");
		i = buf_puts(l1, i, nivel_ok ? "SI" : "NO");
		l1[i] = '\0';

		lcd_screen = 1;
		} else {
		i = buf_puts(l0, 0, "P:");
		i = buf_putfloat(l0, i, presion_actual, 1);
		i = buf_puts(l0, i, " Obj:");
		i = buf_putfloat(l0, i, presion_objetivo, 1);
		l0[i] = '\0';

		i = buf_puts(l1, 0, "Va:");
		i = buf_puts(l1, i, valvula_aire_on ? "ABRE" : "CERR");
		i = buf_puts(l1, i, " PWM:");
		i = buf_putint(l1, i, pwm_bomba_actual);
		l1[i] = '\0';

		lcd_screen = 0;
	}

	lcd_line(0, l0);
	lcd_line(1, l1);
}


// ════════════════════════════════════════════════════
//  SENSOR TEMPERATURA (orquesta onewire + ds18b20)
// ════════════════════════════════════════════════════
void buscarSensoresTemperatura(void) {
	if (direcciones_fijadas) {
		for (uint8_t s = 0; s < NUM_SENSORES_TEMP; s++) {
			uint8_t encontrado = 0;
			uint8_t rom_encontrada[8] = {0};
			uint8_t last_disc = 0;

			while (ow_search(rom_encontrada, &last_disc)) {
				uint8_t igual = 1;
				for (uint8_t b = 0; b < 8; b++) {
					if (rom_encontrada[b] != direccion_temp[s][b]) { igual = 0; break; }
				}
				if (igual) { encontrado = 1; break; }
				if (last_disc == 0) break;
			}

			if (!encontrado && sensor_temp_ok[s]) {
				sensor_temp_ok[s] = 0;
				if (!sensor_falla_reportada[s]) {
					uartEnviarStr_P(PSTR("!! Sensor #"));
					uartEnviarChar('1' + s);
					uartEnviarStr_P(PSTR(" NO detectado\r\n"));
					sensor_falla_reportada[s] = 1;
				}
				if (!msg_buscando_enviado) {
					uartEnviarStr_P(PSTR(">> Buscando sensores...\r\n"));
					msg_buscando_enviado = 1;
				}
				} else if (encontrado && !sensor_temp_ok[s]) {
				sensor_temp_ok[s] = 1;
				if (sensor_falla_reportada[s]) {
					uartEnviarStr_P(PSTR(">> Sensor #"));
					uartEnviarChar('1' + s);
					uartEnviarStr_P(PSTR(" detectado nuevamente\r\n"));
					sensor_falla_reportada[s] = 0;
				}
				} else if (encontrado) {
				sensor_temp_ok[s] = 1;
			}
		}

		if (sensor_temp_ok[0] && sensor_temp_ok[1] && msg_buscando_enviado) {
			uartEnviarStr_P(PSTR(">> Todos los sensores detectados\r\n"));
			msg_buscando_enviado = 0;
		}
		return;
	}

	uint8_t rom[8] = {0};
	uint8_t last_disc = 0;
	uint8_t idx = 0;

	while (idx < NUM_SENSORES_TEMP && ow_search(rom, &last_disc)) {
		for (uint8_t b = 0; b < 8; b++) direccion_temp[idx][b] = rom[b];
		sensor_temp_ok[idx] = 1;
		idx++;
		if (last_disc == 0) break;
	}

	if (idx == NUM_SENSORES_TEMP) {
		direcciones_fijadas = 1;
		uartEnviarStr_P(PSTR(">> Direcciones DS18B20 registradas\r\n"));
		} else {
		for (uint8_t s = 0; s < NUM_SENSORES_TEMP; s++)
		sensor_temp_ok[s] = (s < idx) ? 1 : 0;
	}
}

void leerTemperatura(void) {
	if (!ds18b20_convertir_todos()) return;
	_delay_ms(750);
	for (uint8_t s = 0; s < NUM_SENSORES_TEMP; s++) {
		if (!sensor_temp_ok[s]) { temperatura[s] = -1.0f; continue; }
		float t;
		if (!ds18b20_leer(direccion_temp[s], &t)) {
			sensor_temp_ok[s] = 0;
			temperatura[s] = -1.0f;
			} else {
			temperatura[s] = t;
		}
	}
}


// ════════════════════════════════════════════════════
//  OTROS SENSORES
// ════════════════════════════════════════════════════
void leerNivel(void) {
	uint8_t anterior = nivel_ok;
	nivel_ok = (PIND & (1<<PD2)) ? 1 : 0;   // HIGH=hay agua (flotador invertido)
	if (nivel_ok == 1){
		bomba2_pwm(10); // es un 80%
	}else{
		bombas_stop();
	}
	if (nivel_ok != anterior) {
		uartEnviarStr_P(PSTR(">> Nivel: "));
		uartEnviarStr_P(nivel_ok ? PSTR("HAY AGUA\r\n") : PSTR("SIN AGUA\r\n"));
	}
}

void leerPresion(void) {
	uint16_t adc;
	uint8_t sreg = SREG; cli(); adc = promedioADC; SREG = sreg;  // lectura atomica

	float v = adc * 5.0f / 255.0f;
	float p = (v - 0.2f) / 0.45f;
	if (p < 0) p = 0;
	presion_actual = p;

	static uint8_t conteo_sp = 0;
	if (presion_actual >= PRESION_MAX_SEG) {
		conteo_sp++;
		if (conteo_sp >= 5) {
			uartEnviarStr_P(PSTR("!! SOBREPRESION: "));
			uartEnviarFloat(presion_actual, 2);
			uartEnviarStr_P(PSTR(" kPa\r\n"));
			emergencia_sobrepresion();
			conteo_sp = 0;
		}
		} else {
		conteo_sp = 0;
	}
}


// ════════════════════════════════════════════════════
//  CONTROL M1 — REFRIGERACION
// ════════════════════════════════════════════════════
void control_automatico_refrig(void) {
	if (!compresor_on) {
		if (!valvula_refrig_on) {
			valvulaRefrigAbre();
			uartEnviarStr_P(PSTR(">> Valvula refrig ABIERTA — compresor OFF\r\n"));
		}
		return;
	}

	if (!sensor_temp_ok[0] || temperatura[0] == -1.0f) {
		if (!valvula_refrig_on) {
			valvulaRefrigAbre();
			uartEnviarStr_P(PSTR("!! Sensor #1 sin lectura — valvula ABRE por seguridad\r\n"));
		}
		return;
	}

	if (temperatura[0] > TEMP_ABRE_VALVULA && !valvula_refrig_on) {
		valvulaRefrigAbre();
		uartEnviarStr_P(PSTR(">> AUTO M1: T="));
		uartEnviarFloat(temperatura[0], 1);
		uartEnviarStr_P(PSTR(" C >20 valvula ABRE\r\n"));
	}

	if (temperatura[0] < TEMP_CIERRA_VALVULA && valvula_refrig_on) {
		valvulaRefrigCierra();
		uartEnviarStr_P(PSTR(">> AUTO M1: T="));
		uartEnviarFloat(temperatura[0], 1);
		uartEnviarStr_P(PSTR(" C <18 valvula CIERRA\r\n"));
	}
}

void controlBombaGrande(){
	if (temperatura[0] > 10){
		bomba1_pwm(10);
	}else{
		bombas_stop();
	}
}

void loopRefrig(void) {
	if (millisRefrig(2000)) {
		buscarSensoresTemperatura();
		leerTemperatura();
		controlBombaGrande();
		leerNivel();
		control_automatico_refrig();
	}
}

void apagar_todo_m1(void) {
	compresorOff();
	valvulaRefrigAbre();
	t_apagado = millis_raw();
	compresor_listo = 0;
	uartEnviarStr_P(PSTR(">> Compresor OFF — valvula refrig ABIERTA — reposo 3 min\r\n"));
}

void loopCompresor(void) {
	if (!compresor_listo) {
		if (millis_raw() - t_apagado >= MIN_OFF_MS) {
			compresor_listo = 1;
			uartEnviarStr_P(PSTR(">> Compresor listo para encender\r\n"));
		}
	}
}


// ════════════════════════════════════════════════════
//  CONTROL M4 — AIRE
// ════════════════════════════════════════════════════
void control_automatico_aire(void) {
	float error = presion_objetivo - presion_actual;

	if (presion_actual > presion_objetivo + MARGEN_DESFOGUE) {
		apagar_bomba_aire();
		if (!valvula_aire_on) {
			abrir_valvula_aire();
			uartEnviarStr_P(PSTR(">> AUTO M4: desfogue automatico\r\n"));
		}
		return;
	}

	if (valvula_aire_on && presion_actual <= presion_objetivo) {
		cerrar_valvula_aire();
		apagar_bomba_aire();
		return;
	}

	if (error <= ZONA_MUERTA && error >= -ZONA_MUERTA) {
		apagar_bomba_aire();
		cerrar_valvula_aire();
		return;
	}

	if (error > ZONA_MUERTA) {
		cerrar_valvula_aire();
		int16_t pwm_calc = (int16_t)(error * KP_PWM);
		if (pwm_calc > 0 && pwm_calc < PWM_MIN_ARRANQUE) pwm_calc = PWM_MIN_ARRANQUE;
		if (pwm_calc > PWM_MAX) pwm_calc = PWM_MAX;
		encender_bomba_aire((uint8_t)pwm_calc);
	}
}

void loopAire(void) {
	if (millisAire(200)) {
		leerPresion();
		if (sesion_aire_on) control_automatico_aire();
	}
}

void emergencia_sobrepresion(void) {
	sesion_aire_on = 0;
	apagar_bomba_aire();
	abrir_valvula_aire();
	uartEnviarStr_P(PSTR(">> EMERGENCIA: bomba OFF, valvula ABIERTA\r\n"));
	if (lcd_found) { lcd_line(0, "!! EMERGENCIA !!"); lcd_line(1, "Sobrepresion"); }
	_delay_ms(5000);
	cerrar_valvula_aire();
	uartEnviarStr_P(PSTR(">> Sistema detenido por seguridad\r\n"));
}


// ════════════════════════════════════════════════════
//  COMANDOS
// ════════════════════════════════════════════════════
void cmd_compresor(void) {
	if (!compresor_on) {
		if (compresor_listo) {
			compresorOn();
			uartEnviarStr_P(PSTR(">> Compresor ON\r\n"));
			} else {
			uint32_t restante = MIN_OFF_MS - (millis_raw() - t_apagado);
			uartEnviarStr_P(PSTR(">> Espera "));
			uartEnviarUInt(restante / 1000);
			uartEnviarStr_P(PSTR(" s\r\n"));
		}
		} else {
		apagar_todo_m1();
	}
}

void cmd_valvula_refrig(void) {
	if (!compresor_on) {
		valvulaRefrigAbre();
		uartEnviarStr_P(PSTR(">> Compresor OFF — valvula refrig se mantiene ABIERTA\r\n"));
		return;
	}
	if (valvula_refrig_on) {
		valvulaRefrigCierra();
		uartEnviarStr_P(PSTR(">> Valvula refrig CERRADA\r\n"));
		} else {
		valvulaRefrigAbre();
		uartEnviarStr_P(PSTR(">> Valvula refrig ABIERTA\r\n"));
	}
}

void iniciar_sesion_aire(void) {
	sesion_aire_on = 1;
	cerrar_valvula_aire();
	apagar_bomba_aire();
	uartEnviarStr_P(PSTR(">> Sesion aire iniciada\r\n>> Objetivo: "));
	uartEnviarFloat(presion_objetivo, 2);
	uartEnviarStr_P(PSTR(" kPa\r\n"));
}

void finalizar_sesion_aire(void) {
	sesion_aire_on = 0;
	apagar_bomba_aire();
	abrir_valvula_aire();
	uartEnviarStr_P(PSTR(">> Sesion finalizada — desfogando\r\n"));
}

void cambiar_objetivo(float np) {
	if (np < PRESION_MIN_OBJ) np = PRESION_MIN_OBJ;
	if (np > PRESION_MAX_OBJ) np = PRESION_MAX_OBJ;
	presion_objetivo = np;
	uartEnviarStr_P(PSTR(">> Nuevo objetivo: "));
	uartEnviarFloat(presion_objetivo, 2);
	uartEnviarStr_P(PSTR(" kPa\r\n"));
}

void cmd_estado(void) {
	uartEnviarStr_P(PSTR("================================\r\n"));
	uartEnviarStr_P(PSTR(" M1 - ENFRIAMIENTO\r\n"));
	uartEnviarStr_P(PSTR("  Sensor #1   : ")); uartEnviarStr_P(sensor_temp_ok[0] ? PSTR("DETECTADO\r\n") : PSTR("NO DETECTADO\r\n"));
	uartEnviarStr_P(PSTR("  Temp #1     : "));
	if (temperatura[0] == -1.0f) uartEnviarStr_P(PSTR("sin lectura\r\n"));
	else { uartEnviarFloat(temperatura[0], 1); uartEnviarStr_P(PSTR(" C\r\n")); }
	uartEnviarStr_P(PSTR("  Sensor #2   : ")); uartEnviarStr_P(sensor_temp_ok[1] ? PSTR("DETECTADO\r\n") : PSTR("NO DETECTADO\r\n"));
	uartEnviarStr_P(PSTR("  Temp #2     : "));
	if (temperatura[1] == -1.0f) uartEnviarStr_P(PSTR("sin lectura\r\n"));
	else { uartEnviarFloat(temperatura[1], 1); uartEnviarStr_P(PSTR(" C\r\n")); }
	uartEnviarStr_P(PSTR("  Nivel agua  : ")); uartEnviarStr_P(nivel_ok ? PSTR("HAY AGUA\r\n") : PSTR("SIN AGUA\r\n"));
	uartEnviarStr_P(PSTR("  Compresor   : ")); uartEnviarStr_P(compresor_on ? PSTR("ON\r\n") : PSTR("OFF\r\n"));
	uartEnviarStr_P(PSTR("  Valv.refrig : ")); uartEnviarStr_P(valvula_refrig_on ? PSTR("ABIERTA\r\n") : PSTR("CERRADA\r\n"));
	uartEnviarStr_P(PSTR("  Timer reposo: "));
	if (compresor_listo) { uartEnviarStr_P(PSTR("OK\r\n")); }
	else { uartEnviarUInt((MIN_OFF_MS - (millis_raw() - t_apagado)) / 1000); uartEnviarStr_P(PSTR(" s\r\n")); }
	uartEnviarStr_P(PSTR("--------------------------------\r\n"));
	uartEnviarStr_P(PSTR(" M4 - AIRE\r\n"));
	uartEnviarStr_P(PSTR("  Presion     : ")); uartEnviarFloat(presion_actual, 2); uartEnviarStr_P(PSTR(" kPa\r\n"));
	uartEnviarStr_P(PSTR("  Objetivo    : ")); uartEnviarFloat(presion_objetivo, 2); uartEnviarStr_P(PSTR(" kPa\r\n"));
	uartEnviarStr_P(PSTR("  Bomba PWM   : ")); uartEnviarUInt(pwm_bomba_actual); uartEnviarStr_P(PSTR("\r\n"));
	uartEnviarStr_P(PSTR("  Valv.aire   : ")); uartEnviarStr_P(valvula_aire_on ? PSTR("ABIERTA\r\n") : PSTR("CERRADA\r\n"));
	uartEnviarStr_P(PSTR("  Sesion      : ")); uartEnviarStr_P(sesion_aire_on ? PSTR("ACTIVA\r\n") : PSTR("INACTIVA\r\n"));
	uartEnviarStr_P(PSTR("  LCD I2C     : ")); uartEnviarStr_P(lcd_found ? PSTR("OK\r\n") : PSTR("NO DETECTADA\r\n"));
	uartEnviarStr_P(PSTR("================================\r\n"));
}

void imprimir_ayuda(void) {
	uartEnviarStr_P(PSTR("================================\r\n"));
	uartEnviarStr_P(PSTR(" Proyecto Planetado (BT + LCD)\r\n"));
	uartEnviarStr_P(PSTR("================================\r\n"));
	uartEnviarStr_P(PSTR(" M1: c=compresor  v=valvRefrig\r\n"));
	uartEnviarStr_P(PSTR(" M4: i=iniciar    f=finalizar\r\n"));
	uartEnviarStr_P(PSTR("     d=abrirAire  e=cerrarAire\r\n"));
	uartEnviarStr_P(PSTR("     +/-=objetivo p#=fijar\r\n"));
	uartEnviarStr_P(PSTR(" s=estado  ?=ayuda\r\n"));
	uartEnviarStr_P(PSTR("================================\r\n"));
}

void procesarComando(char cmd) {
	switch (cmd) {
		case 'c': cmd_compresor();         break;
		case 'v': cmd_valvula_refrig();    break;
		case 'i': iniciar_sesion_aire();   break;
		case 'f': finalizar_sesion_aire(); break;
		case 'd': abrir_valvula_aire();    break;
		case 'e': cerrar_valvula_aire();   break;
		case '+': cambiar_objetivo(presion_objetivo + 0.5f); break;
		case '-': cambiar_objetivo(presion_objetivo - 0.5f); break;
		case 'p': {
			float np = uartParseFloat();
			if (np > 0) cambiar_objetivo(np);
			else uartEnviarStr_P(PSTR("Ejemplo: p7.5\r\n"));
			break;
		}
		case 's': cmd_estado();     break;
		case '?': imprimir_ayuda(); break;
		default: break;
	}
}


// ════════════════════════════════════════════════════
//  MAIN
// ════════════════════════════════════════════════════
int main(void) {
	puertosInit();
	estadoSeguroInit();
	timerTickInit();
	pwmInit();
	bombas_init();
	adcInit();
	uartInit();
	interrupcionesInit();
	sei();
	onewireInit();
	buscarSensoresTemperatura();

	I2C_Init();
	_delay_ms(100);
	lcd_found = i2c_ping(LCD_ADDR_W);
	if (lcd_found) {
		lcd_init();
		lcd_line(0, "Planetado BT+LCD");
		lcd_line(1, "Iniciando...");
		_delay_ms(1000);
	}

	imprimir_ayuda();
	uartEnviarStr_P(PSTR(">> Sistema listo\r\n"));
	uartEnviarStr_P(PSTR(">> Compresor OFF — valvula refrigerante ABIERTA\r\n"));
	if (lcd_found) actualizar_lcd();

	while (1) {
		loopRefrig();
		loopAire();
		loopCompresor();

		if (millisLCD(LCD_REFRESH_MS)) actualizar_lcd();

		if (uartDisponible()) {
			char cmd = uartLeer();
			if (cmd) procesarComando(cmd);
		}
	}
}