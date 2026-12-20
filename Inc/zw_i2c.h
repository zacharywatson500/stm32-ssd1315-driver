/*
 * zw_i2c.h
 *
 *  Created on: Oct 29, 2026
 *      Author: zwlem
 */

#ifndef ZW_I2C_H_
#define ZW_I2C_H_

#include "stm32f4xx.h"
#include "stm32f4xx_ll_i2c.h"

typedef enum i2c_state {
	I2C_STATE_IDLE,       //Bus is free no transaction in progress
	I2C_STATE_START_TX,   //Start bit requested; waiting for hardware SB flag
	I2C_STATE_ADDR_TX,    //Slave Address sent. waiting for hardware ADDR flag (ACK)
	I2C_STATE_DATA_TX,    //Streaming payload bytes into DR on each TXE interrupt
	I2C_STATE_WAIT_BTF,   //All bytes loaded into DR; waiting for BTF before sending
	I2C_STATE_ERROR
}I2C_State_t;


typedef struct {
	volatile I2C_State_t state;    // Current phase of state machine
	uint8_t slave_addr;            // 7-bit I2C target address (unshifted)
	uint8_t * buffer;              // Pointer to caller's transmit buffer
	uint16_t length;               // Total number of bytes to transmit
	uint16_t index;                // Index of the next byte to load into I2c1->DR
} I2C_Transaction_t;

extern volatile I2C_Transaction_t i2c_tx;

void i2c1_interrupt_init(void);
int  i2c1_write_async(uint8_t saddr, uint8_t *data, uint16_t len);
void i2c_init(void);
uint32_t i2c1_is_bus_busy(void);

#endif /* ZW_I2C_H_ */
