// ════════════════════════════════════════════════════
// Proyecto Planetado — main (LCD I2C + Bluetooth HC-05)
// ATmega16 @ 8 MHz (RC interno) — avr-gcc
//
// MODULOS (cada uno con su .h/.c):
//   config.h              parametros
//   timer.c   timer.h     Timer2 1 ms, millis  (Timer1 libre para bombas)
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
//  CAMBIOS DE ESTA SESION
//   - Temperatura NO bloqueante: maquina de estados con tick_ms (adios _delay_ms 750).
//   - Bombas sin pisarse: cada bomba usa su propio bombaX_pwm(0); nunca bombas_stop()
//     para apagar una sola. Sin agua -> ambas a 0 (no operar en seco).
//   - Control M1 por RANGO de temperatura (limites configurables en runtime).
//       temp >= limite_alto  -> abre valvula + APAGA compresor (proteccion).
//       temp <  limite_bajo  -> cierra valvula (regulacion, igual que antes).
//       banda intermedia     -> mantiene estado.
//   - Menu nuevo: se quito control directo de valvula (v). Ahora 'l#' y 'h#'
//     fijan el rango; el rango maneja valvula y compresor.
//   - Flush del buffer UART tras arranque (descarta ruido del enlace HC-05).
//
//  NOTA RELOJ: se usa RC interno 8 MHz. Su deriva (peor con temperatura) es la
//  causa probable de la basura serial intermitente. Mitigacion firmware abajo en
//  main(): ajuste de OSCCAL. Solucion real = cristal externo.
//
// ════════════════════════════════════════════════════
//  CABLEADO
//   PB5 → Compresor             (HIGH=ON  / LOW=OFF)   [PB5=MOSI/ISP]
//   PB6 → Valvula refrigerante  (LOW=ABRE / HIGH=CIERRA)[PB6=MISO/ISP]
//         *** Desconectar circuito antes de reprogramar in-circuit ***
//   PD5 → Bomba 1 agua PWM (OC1A, puente H)
//   PD4 → Bomba 2 agua PWM (OC1B, MOSFET)
//   PD6 → DS18B20 (1-Wire)
//   PD7 → Valvula aire          (LOW=ABRE / HIGH=CIERRA)[INVERTIDO]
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
#include <avr/wdt.h>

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

// Duty de prueba en seco (no maltratar bomba sin agua). Subir al integrar carga.
#define DUTY_PRUEBA        70
// Bomba de aire: encendido fijo a 80 % (204 de 255).
#define PWM_AIRE_ON        204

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
uint8_t  refrig_activo     = 0;   // termostato M1 activo (lo enciende t#)
uint8_t  valvula_refrig_on = 1;   // 1 = abierta
float    temperatura[NUM_SENSORES_TEMP] = {-1.0f, -1.0f};
uint8_t  nivel_ok          = 1;
uint32_t t_apagado         = 0;

// Rango de temperatura configurable (reemplaza las constantes fijas como setpoint)
float    temp_lim_bajo     = TEMP_CIERRA_VALVULA;   // <  bajo  -> cierra valvula
float    temp_lim_alto     = TEMP_ABRE_VALVULA;     // >= alto  -> abre + apaga compresor

// Estado maestro del sistema (on/off). Arranca APAGADO: solo Bluetooth vivo.
uint8_t  sistema_encendido = 0;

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
void apagar_bomba_aire(void);
void abrir_valvula_aire(void);
void cerrar_valvula_aire(void);
void encender_bomba_aire(uint8_t pwm);
void actualizar_lcd(void);
void buscarSensoresTemperatura(void);
void tempTask(void);
void leerPresion(void);


// ════════════════════════════════════════════════════
//  RELAYS Y PWM
// ════════════════════════════════════════════════════
// Compresor: HIGH=ON, LOW=OFF
void compresorOn(void)         { PORTB |=  (1<<PB5); compresor_on = 1; }
void compresorOff(void)        { PORTB &= ~(1<<PB5); compresor_on = 0; }

// Valvula refrig: LOW=ABRE, HIGH=CIERRA
void valvulaRefrigAbre(void)   { PORTB &= ~(1<<PB6); valvula_refrig_on = 1; }
void valvulaRefrigCierra(void) { PORTB |=  (1<<PB6); valvula_refrig_on = 0; }

// Valvula aire (M4): LOW=ABRE, HIGH=CIERRA  [INVERTIDO]
void valvulaAireAbre(void)     { PORTD &= ~(1<<PD7); valvula_aire_on = 1; }
void valvulaAireCierra(void)   { PORTD |=  (1<<PD7); valvula_aire_on = 0; }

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
	// PD4/PD5 son OC1B/OC1A (PWM bombas) — los configura bombas_init().
	// PB5=compresor OFF=LOW | PB6=refrig ABRE=LOW | PD7=aire CERRADA=HIGH [INVERTIDO]
	PORTB &= ~((1<<PB5)|(1<<PB6));
	PORTD |=  (1<<PD7);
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

		i = buf_puts(l1, 0, "Rng:");
		i = buf_putfloat(l1, i, temp_lim_bajo, 0);
		i = buf_puts(l1, i, "-");
		i = buf_putfloat(l1, i, temp_lim_alto, 0);
		i = buf_puts(l1, i, valvula_refrig_on ? " Ab" : " Ce");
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

// ── Lectura de temperatura NO bloqueante ──
// Antes: ds18b20_convertir_todos() + _delay_ms(750) congelaba el bucle.
// Ahora: maquina de estados temporizada con tick_ms. Llamar tempTask() cada
// vuelta del bucle; disparar la conversion con tempTrigger() solo en IDLE.
enum { TEMP_IDLE = 0, TEMP_ESPERA, TEMP_LEE };
static uint8_t  temp_estado = TEMP_IDLE;
static uint32_t temp_t0     = 0;

uint8_t tempOcupado(void) { return temp_estado != TEMP_IDLE; }

void tempTrigger(void) {
	if (temp_estado != TEMP_IDLE) return;          // ya hay conversion en curso
	if (!ds18b20_convertir_todos()) {              // sin presencia en el bus
		for (uint8_t s = 0; s < NUM_SENSORES_TEMP; s++) temperatura[s] = -1.0f;
		return;
	}
	temp_t0     = tick_ms;
	temp_estado = TEMP_ESPERA;
}

void tempTask(void) {
	switch (temp_estado) {
		case TEMP_ESPERA:
		if (tick_ms - temp_t0 >= 750UL) temp_estado = TEMP_LEE;   // conversion lista
		break;

		case TEMP_LEE:
		for (uint8_t s = 0; s < NUM_SENSORES_TEMP; s++) {
			if (!sensor_temp_ok[s]) { temperatura[s] = -1.0f; continue; }
			float t;
			if (!ds18b20_leer(direccion_temp[s], &t)) {
				sensor_temp_ok[s] = 0;
				temperatura[s]    = -1.0f;
				} else {
				temperatura[s] = t;
			}
		}
		temp_estado = TEMP_IDLE;
		break;

		default: /* TEMP_IDLE */ break;
	}
}


// ════════════════════════════════════════════════════
//  OTROS SENSORES Y BOMBAS DE AGUA
// ════════════════════════════════════════════════════
// Nivel manda sobre seguridad de bombas: sin agua, ambas a 0 (no operar en seco).
void leerNivel(void) {
	uint8_t anterior = nivel_ok;
	nivel_ok = (PIND & (1<<PD2)) ? 1 : 0;   // HIGH=hay agua
	if (!nivel_ok) {
		bomba1_pwm(0);
		bomba2_pwm(0);
	}
	if (nivel_ok != anterior) {
		uartEnviarStr_P(PSTR(">> Nivel: "));
		uartEnviarStr_P(nivel_ok ? PSTR("HAY AGUA\r\n") : PSTR("SIN AGUA\r\n"));
	}
}

// Bomba 1 (puente H): ON cuando la temperatura esta DENTRO del rango.
// Apaga SOLO la bomba 1 (no usa bombas_stop, que mataria la bomba 2).
void controlBombaGrande(void) {
	if (!nivel_ok) { bomba1_pwm(0); return; }              // sin agua: no arrancar
	if (temperatura[0] == -1.0f) { bomba1_pwm(0); return; } // sin lectura: off
	if (temperatura[0] >= temp_lim_bajo && temperatura[0] <= temp_lim_alto)
	bomba1_pwm(DUTY_PRUEBA);
	else
	bomba1_pwm(0);
}

// Bomba 2 (MOSFET): SIEMPRE activa mientras haya agua. Apaga SOLO la bomba 2.
void controlBombaCirc(void) {
	if (!nivel_ok) { bomba2_pwm(0); return; }
	bomba2_pwm(DUTY_PRUEBA);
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
//  CONTROL M1 — REFRIGERACION (por rango de temperatura)
// ════════════════════════════════════════════════════
// Termostato de enfriamiento (se activa con t#):
//   T >= limite alto  -> ABRE electrovalvula + ENCIENDE compresor (respeta reposo)
//   T <= limite bajo   -> SOLO cierra electrovalvula (compresor sigue ON)
//   banda intermedia   -> mantiene estado
void control_automatico_refrig(void) {
	if (!refrig_activo) return;             // termostato no encendido

	// Sensor #1 sin lectura: seguridad, apaga compresor.
	if (!sensor_temp_ok[0] || temperatura[0] == -1.0f) {
		if (compresor_on) {
			compresorOff();
			t_apagado = millis_raw();
			compresor_listo = 0;
			uartEnviarStr_P(PSTR("!! Sensor #1 sin lectura — compresor OFF\r\n"));
		}
		return;
	}

	// T por encima del limite alto: enfriar.
	if (temperatura[0] >= temp_lim_alto) {
		if (!valvula_refrig_on) valvulaRefrigAbre();   // electrovalvula ABRE
		if (!compresor_on) {
			if (compresor_listo) {
				compresorOn();
				uartEnviarStr_P(PSTR(">> AUTO M1: T="));
				uartEnviarFloat(temperatura[0], 1);
				uartEnviarStr_P(PSTR(" C >= alto — compresor ON + valvula ABRE\r\n"));
				} else {
				uint32_t restante = MIN_OFF_MS - (millis_raw() - t_apagado);
				uartEnviarStr_P(PSTR(">> AUTO M1: en reposo, espera "));
				uartEnviarUInt(restante / 1000);
				uartEnviarStr_P(PSTR(" s\r\n"));
			}
		}
		return;
	}

	// T por debajo del limite bajo: SOLO cierra la electrovalvula; compresor sigue ON.
	if (temperatura[0] <= temp_lim_bajo) {
		if (valvula_refrig_on) {
			valvulaRefrigCierra();
			uartEnviarStr_P(PSTR(">> AUTO M1: T="));
			uartEnviarFloat(temperatura[0], 1);
			uartEnviarStr_P(PSTR(" C <= bajo — valvula CIERRA (compresor sigue ON)\r\n"));
		}
		return;
	}
	// Banda intermedia: mantiene estado previo (histeresis).
}

void loopCompresor(void) {
	if (!compresor_listo) {
		if (millis_raw() - t_apagado >= MIN_OFF_MS) {
			compresor_listo = 1;
			uartEnviarStr_P(PSTR(">> Compresor listo para encender\r\n"));
		}
	}
}

void loopRefrig(void) {
	if (millisRefrig(2000)) {
		if (!tempOcupado()) {            // no tocar el bus 1-Wire en plena conversion
			buscarSensoresTemperatura();
			tempTrigger();               // dispara conversion; NO bloquea
		}
		leerNivel();                     // primero nivel (autoridad de seguridad)
		controlBombaGrande();
		controlBombaCirc();
		control_automatico_refrig();     // usa la ultima temperatura disponible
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
		encender_bomba_aire(PWM_AIRE_ON);   // encendido fijo a 80 %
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
// Fija el rango por temperatura CENTRO: bajo = centro-2, alto = centro+2.
// Asigna ambos de golpe (sin recorte mutuo) -> gap fijo de 4 C, nunca se invierte.
// Activa el termostato M1: el control por temperatura maneja compresor y valvula.
void cmd_rango_centro(float centro) {
	if (centro < -8.0f) centro = -8.0f;     // bajo no menor a -10
	if (centro > 58.0f) centro = 58.0f;     // alto no mayor a 60
	temp_lim_bajo = centro - 2.0f;
	temp_lim_alto = centro + 2.0f;
	refrig_activo = 1;                        // enciende termostato
	uartEnviarStr_P(PSTR(">> Enfriamiento activo. Rango: "));
	uartEnviarFloat(temp_lim_bajo, 1);
	uartEnviarStr_P(PSTR(" .. "));
	uartEnviarFloat(temp_lim_alto, 1);
	uartEnviarStr_P(PSTR(" C (centro "));
	uartEnviarFloat(centro, 1);
	uartEnviarStr_P(PSTR(")\r\n"));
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
	uartEnviarStr_P(PSTR("  Sistema     : ")); uartEnviarStr_P(sistema_encendido ? PSTR("ENCENDIDO\r\n") : PSTR("APAGADO\r\n"));
	uartEnviarStr_P(PSTR(" M1 - ENFRIAMIENTO\r\n"));
	uartEnviarStr_P(PSTR("  Sensor #1   : ")); uartEnviarStr_P(sensor_temp_ok[0] ? PSTR("DETECTADO\r\n") : PSTR("NO DETECTADO\r\n"));
	uartEnviarStr_P(PSTR("  Temp #1     : "));
	if (temperatura[0] == -1.0f) uartEnviarStr_P(PSTR("sin lectura\r\n"));
	else { uartEnviarFloat(temperatura[0], 1); uartEnviarStr_P(PSTR(" C\r\n")); }
	uartEnviarStr_P(PSTR("  Sensor #2   : ")); uartEnviarStr_P(sensor_temp_ok[1] ? PSTR("DETECTADO\r\n") : PSTR("NO DETECTADO\r\n"));
	uartEnviarStr_P(PSTR("  Temp #2     : "));
	if (temperatura[1] == -1.0f) uartEnviarStr_P(PSTR("sin lectura\r\n"));
	else { uartEnviarFloat(temperatura[1], 1); uartEnviarStr_P(PSTR(" C\r\n")); }
	uartEnviarStr_P(PSTR("  Rango temp  : "));
	uartEnviarFloat(temp_lim_bajo, 1); uartEnviarStr_P(PSTR(" .. "));
	uartEnviarFloat(temp_lim_alto, 1); uartEnviarStr_P(PSTR(" C\r\n"));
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
	uartEnviarStr_P(PSTR(" on=encender   off=apagar todo\r\n"));
	uartEnviarStr_P(PSTR(" M1: t#=temp centro -> enfria\r\n"));
	uartEnviarStr_P(PSTR("        (ej. t19 -> rango 17..21)\r\n"));
	uartEnviarStr_P(PSTR(" M4: i=iniciar    f=finalizar\r\n"));
	uartEnviarStr_P(PSTR("     +/-=objetivo p#=fijar\r\n"));
	uartEnviarStr_P(PSTR(" s=estado  ?=ayuda\r\n"));
	uartEnviarStr_P(PSTR("================================\r\n"));
}

// Lee las letras minusculas que siguen al primer caracter (para "on"/"off"),
// con timeout corto. El ISR ya descarta \r\n.
static void leerResto(char *buf, uint8_t maxlen) {
	uint32_t t0 = millis_raw();
	uint8_t n = 0;
	while (millis_raw() - t0 < 80UL && n < (uint8_t)(maxlen - 1)) {
		if (uartDisponible()) {
			char c = uartLeer();
			if (c >= 'a' && c <= 'z') buf[n++] = c;
			else break;
		}
	}
	buf[n] = '\0';
}

// Apaga el sistema entero: todos los actuadores a estado pasivo. Solo BT sigue.
void sistema_off(void) {
	estadoSeguroInit();        // compresor OFF, valv refrig ABRE, valv aire CIERRA, bomba aire 0
	bombas_stop();             // bombas de agua a 0
	refrig_activo  = 0;
	sesion_aire_on = 0;
	bomba_aire_on  = 0;
	sistema_encendido = 0;
	uartEnviarStr_P(PSTR(">> SISTEMA APAGADO (solo Bluetooth activo)\r\n"));
	if (lcd_found) { lcd_line(0, "Sistema OFF"); lcd_line(1, "Manda on"); }
}

// Enciende el sistema: estado pasivo seguro, busca sensores y habilita el bucle.
// NO arranca enfriamiento (eso lo hace t#).
void sistema_on(void) {
	estadoSeguroInit();             // compresor OFF, valv refrig ABRE, valv aire CIERRA, bomba aire 0
	bombas_stop();                  // bombas agua a 0
	refrig_activo  = 0;             // termostato espera a t#
	sesion_aire_on = 0;
	buscarSensoresTemperatura();    // busca sensores AHORA (no estando apagado)
	sistema_encendido = 1;
	uartEnviarStr_P(PSTR(">> SISTEMA ENCENDIDO. Manda t# para enfriar.\r\n"));
	if (lcd_found) { lcd_line(0, "Sistema ON"); lcd_line(1, "t#=temp i=aire"); }
}

void procesarComando(char cmd) {
	// 'o' = on/off. Se procesa SIEMPRE (incluso apagado).
	if (cmd == 'o') {
		char rest[4];
		leerResto(rest, 4);
		if (rest[0] == 'n' && rest[1] == '\0')  sistema_on();
		else if (rest[0] == 'f')                sistema_off();   // "off" o "of"
		else uartEnviarStr_P(PSTR(">> Usa: on / off\r\n"));
		return;
	}

	// Estado y ayuda funcionan apagado; el resto requiere sistema encendido.
	if (!sistema_encendido && cmd != 's' && cmd != '?') {
		uartEnviarStr_P(PSTR(">> Sistema apagado. Manda 'on'\r\n"));
		return;
	}

	switch (cmd) {
		case 't': {
			float centro = uartParseFloat();
			cmd_rango_centro(centro);   // bajo=centro-2, alto=centro+2
			break;
		}
		case 'i': iniciar_sesion_aire();   break;
		case 'f': finalizar_sesion_aire(); break;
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
	// Captura la causa del ultimo reset ANTES de tocar nada (diagnostico del
	// "menu repetido": si reinicia solo, aqui se vera por que).
	uint8_t reset_cause = MCUCSR;
	MCUCSR = 0;
	wdt_disable();            // descarta watchdog colgado como causa de reboot

	// RC interno: ajuste fino de OSCCAL para estabilizar el baud del UART.
	// Sube/baja este offset en pruebas hasta que cese la basura serial.
	// (Cero = valor de fabrica; rango util tipico unas pocas unidades.)
	// OSCCAL += 0;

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

	I2C_Init();
	_delay_ms(100);
	lcd_found = i2c_ping(LCD_ADDR_W);
	if (lcd_found) {
		lcd_init();
		lcd_line(0, "Planetado BT+LCD");
		lcd_line(1, "Iniciando...");
		_delay_ms(1000);
	}

	// Descarta ruido que el enlace HC-05 deja en el buffer durante el arranque.
	while (uartDisponible()) (void)uartLeer();

	imprimir_ayuda();
	uartEnviarStr_P(PSTR(">> Sistema listo\r\n"));
	// Reporta por que arranco (diagnostico de reboots repetidos).
	uartEnviarStr_P(PSTR(">> Reset: "));
	if (reset_cause & (1<<PORF))  uartEnviarStr_P(PSTR("POWER-ON "));   // encendido normal
	if (reset_cause & (1<<EXTRF)) uartEnviarStr_P(PSTR("EXTERNO "));    // pin RESET
	if (reset_cause & (1<<BORF))  uartEnviarStr_P(PSTR("BROWN-OUT "));  // caida de VCC
	if (reset_cause & (1<<WDRF))  uartEnviarStr_P(PSTR("WATCHDOG "));   // watchdog
	if (reset_cause == 0)         uartEnviarStr_P(PSTR("(sin flag) "));
	uartEnviarStr_P(PSTR("\r\n"));
	uartEnviarStr_P(PSTR(">> APAGADO. Manda 'on' para encender.\r\n"));
	if (lcd_found) { lcd_line(0, "Sistema APAGADO"); lcd_line(1, "on = encender"); }

	while (1) {
		// Sensores y control SOLO con sistema encendido. Apagado = solo Bluetooth.
		if (sistema_encendido) {
			tempTask();        // avanza la lectura de temperatura sin bloquear
			loopRefrig();
			loopAire();
			loopCompresor();
			if (millisLCD(LCD_REFRESH_MS)) actualizar_lcd();
		}

		// Bluetooth siempre vivo (asi se recibe 'on' estando apagado).
		if (uartDisponible()) {
			char cmd = uartLeer();
			// [DEBUG RX] Eco del byte recibido como decimal. Quita este bloque
			// cuando RX quede confirmado. 't'=116 'i'=105 's'=115 '?'=63.
			uartEnviarStr_P(PSTR(">> RX="));
			uartEnviarUInt((uint8_t)cmd);
			uartEnviarStr_P(PSTR("\r\n"));
			if (cmd) procesarComando(cmd);
		}
	}
}
