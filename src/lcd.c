/*
 * lcd.c — Driver LCD HD44780 via PCF8574 (I2C), modo 4 bits
 */
#include "lcd.h"
#include "I2C_Master_H_file.h"
#include <util/delay.h>

#define LCD_BL  0x08U    // backlight
#define LCD_EN  0x04U    // enable
#define LCD_RS  0x01U    // register select

static void lcd_pcf_write(uint8_t data) {
    (void)I2C_Start((char)LCD_ADDR_W);
    (void)I2C_Write((char)data);
    I2C_Stop();
}

static void lcd_nibble(uint8_t nibble, uint8_t flags) {
    uint8_t base = (uint8_t)(((nibble & 0x0FU) << 4) | LCD_BL | flags);
    lcd_pcf_write((uint8_t)(base | LCD_EN));
    _delay_us(1);
    lcd_pcf_write(base);
    _delay_us(50);
}

void lcd_cmd(uint8_t command) {
    lcd_nibble((uint8_t)(command >> 4), 0U);
    lcd_nibble((uint8_t)(command & 0x0FU), 0U);
    if ((command == 0x01U) || (command == 0x02U)) _delay_ms(2);
}

void lcd_char(char value) {
    uint8_t data = (uint8_t)value;
    lcd_nibble((uint8_t)(data >> 4), LCD_RS);
    lcd_nibble((uint8_t)(data & 0x0FU), LCD_RS);
}

void lcd_cursor(uint8_t row, uint8_t column) {
    uint8_t address = (row == 0U) ? 0x80U : 0xC0U;
    lcd_cmd((uint8_t)(address + (column & 0x0FU)));
}

void lcd_line(uint8_t row, const char *text) {
    uint8_t finished = 0U;
    lcd_cursor(row, 0U);
    for (uint8_t i = 0U; i < 16U; i++) {
        char value = ' ';
        if (finished == 0U) {
            if (*text == '\0') finished = 1U;
            else value = *text++;
        }
        lcd_char(value);
    }
}

void lcd_clear(void) {
    lcd_cmd(0x01U);
}

void lcd_init(void) {
    uint8_t reset_nibble, mode_nibble;
    _delay_ms(50);
    reset_nibble = (uint8_t)(0x30U | LCD_BL);

    lcd_pcf_write((uint8_t)(reset_nibble | LCD_EN)); _delay_us(1);
    lcd_pcf_write(reset_nibble); _delay_ms(5);
    lcd_pcf_write((uint8_t)(reset_nibble | LCD_EN)); _delay_us(1);
    lcd_pcf_write(reset_nibble); _delay_us(150);
    lcd_pcf_write((uint8_t)(reset_nibble | LCD_EN)); _delay_us(1);
    lcd_pcf_write(reset_nibble); _delay_us(150);

    mode_nibble = (uint8_t)(0x20U | LCD_BL);
    lcd_pcf_write((uint8_t)(mode_nibble | LCD_EN)); _delay_us(1);
    lcd_pcf_write(mode_nibble); _delay_us(150);

    lcd_cmd(0x28U); // 4 bits, 2 lineas, 5x8
    lcd_cmd(0x08U); // display off
    lcd_cmd(0x01U); // clear
    lcd_cmd(0x06U); // entry mode
    lcd_cmd(0x0CU); // display on, cursor off
}

uint8_t i2c_ping(uint8_t address_w) {
    uint8_t result = I2C_Start((char)address_w);
    I2C_Stop();
    return (result == 1U) ? 1U : 0U;
}
