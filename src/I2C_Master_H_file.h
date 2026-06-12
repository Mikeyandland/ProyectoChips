/*
 * I2C_Master_H_file.h
 */
#ifndef I2C_MASTER_H_FILE_H_
#define I2C_MASTER_H_FILE_H_

#ifndef F_CPU
  #define F_CPU 8000000UL        /* 8 MHz — cambia si usas otro cristal */
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <math.h>

#define SCL_CLK 100000L          /* I2C a 100 kHz */
#define BITRATE(TWSR) ((F_CPU/SCL_CLK)-16)/(2*pow(4,(TWSR&((1<<TWPS0)|(1<<TWPS1)))))

void     I2C_Init(void);
uint8_t  I2C_Start(char write_address);
uint8_t  I2C_Repeated_Start(char read_address);
void     I2C_Stop(void);
void     I2C_Start_Wait(char write_address);
uint8_t  I2C_Write(char data);
char     I2C_Read_Ack(void);
char     I2C_Read_Nack(void);

#endif /* I2C_MASTER_H_FILE_H_ */
