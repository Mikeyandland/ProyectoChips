/*
 * lcd.h — LCD 16x2 con expansor PCF8574 por I2C
 */
#ifndef LCD_H
#define LCD_H

#include "config.h"

#define LCD_ADDR_W  0x4EU    // 0x27 << 1 (cambiar a 0x7E si el modulo es 0x3F)

void    lcd_init(void);
void    lcd_clear(void);
void    lcd_cmd(uint8_t command);
void    lcd_char(char value);
void    lcd_cursor(uint8_t row, uint8_t column);
void    lcd_line(uint8_t row, const char *text);   // texto en RAM
uint8_t i2c_ping(uint8_t address_w);               // 1 si responde ACK

#endif /* LCD_H */
