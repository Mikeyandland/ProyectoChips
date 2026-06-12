/*
 * I2C_Master_C_file.c
 *
 * Codigos de estado TWI:
 *  0x08  START transmitido correctamente
 *  0x10  REPEATED START transmitido
 *  0x18  SLA+W enviado, ACK recibido
 *  0x20  SLA+W enviado, NACK recibido (esclavo no responde)
 *  0x28  Byte de datos enviado, ACK recibido
 *  0x30  Byte de datos enviado, NACK recibido
 *  0x40  SLA+R enviado, ACK recibido
 *  0x48  SLA+R enviado, NACK recibido
 *  0x50  Byte recibido, ACK enviado al esclavo
 *  0x58  Byte recibido, NACK enviado al esclavo
 */

#include "I2C_Master_H_file.h"

uint16_t timeout = 10000;

void I2C_Init(void)
{
	TWBR = BITRATE(TWSR = 0x00);
}

uint8_t I2C_Start(char write_address)
{
	uint8_t status;
	TWCR = (1<<TWSTA)|(1<<TWEN)|(1<<TWINT);
	while (!(TWCR & (1<<TWINT))) {
		timeout--;
		if (timeout <= 0) break;
	}
	timeout = 10000;

	status = TWSR & 0xF8;
	if (status != 0x08) return 0;

	TWDR = write_address;
	TWCR = (1<<TWEN)|(1<<TWINT);
	while (!(TWCR & (1<<TWINT))) {
		timeout--;
		if (timeout <= 0) break;
	}
	timeout = 10000;

	status = TWSR & 0xF8;
	if (status == 0x18) return 1;
	if (status == 0x20) return 2;
	else                return 3;
}

uint8_t I2C_Repeated_Start(char read_address)
{
	uint8_t status;
	TWCR = (1<<TWSTA)|(1<<TWEN)|(1<<TWINT);
	while (!(TWCR & (1<<TWINT))) {
		timeout--;
		if (timeout <= 0) break;
	}
	timeout = 10000;

	status = TWSR & 0xF8;
	if (status != 0x10) return 0;

	TWDR = read_address;
	TWCR = (1<<TWEN)|(1<<TWINT);
	while (!(TWCR & (1<<TWINT))) {
		timeout--;
		if (timeout <= 0) break;
	}
	timeout = 10000;

	status = TWSR & 0xF8;
	if (status == 0x40) return 1;
	if (status == 0x20) return 2;
	else                return 3;
}

void I2C_Stop(void)
{
	TWCR = (1<<TWSTO)|(1<<TWINT)|(1<<TWEN);
	while (TWCR & (1<<TWSTO)) {
		timeout--;
		if (timeout <= 0) break;
	}
	timeout = 10000;
}

void I2C_Start_Wait(char write_address)
{
	uint8_t status;
	while (1) {
		TWCR = (1<<TWSTA)|(1<<TWEN)|(1<<TWINT);
		while (!(TWCR & (1<<TWINT))) {
			timeout--;
			if (timeout <= 0) break;
		}
		timeout = 10000;

		status = TWSR & 0xF8;
		if (status != 0x08) continue;

		TWDR = write_address;
		TWCR = (1<<TWEN)|(1<<TWINT);
		while (!(TWCR & (1<<TWINT))) {
			timeout--;
			if (timeout <= 0) break;
		}
		timeout = 10000;

		status = TWSR & 0xF8;
		if (status != 0x18) {
			I2C_Stop();
			continue;
		}
		break;
	}
}

uint8_t I2C_Write(char data)
{
	uint8_t status;
	TWDR = data;
	TWCR = (1<<TWEN)|(1<<TWINT);
	while (!(TWCR & (1<<TWINT))) {
		timeout--;
		if (timeout <= 0) break;
	}
	timeout = 10000;

	status = TWSR & 0xF8;
	if (status == 0x28) return 0;
	if (status == 0x30) return 1;
	else                return 2;
}

char I2C_Read_Ack(void)
{
	TWCR = (1<<TWEN)|(1<<TWINT)|(1<<TWEA);
	while (!(TWCR & (1<<TWINT))) {
		timeout--;
		if (timeout <= 0) break;
	}
	timeout = 10000;
	return TWDR;
}

char I2C_Read_Nack(void)
{
	TWCR = (1<<TWEN)|(1<<TWINT);
	while (!(TWCR & (1<<TWINT))) {
		timeout--;
		if (timeout <= 0) break;
	}
	timeout = 10000;
	return TWDR;
}
