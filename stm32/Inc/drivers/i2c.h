#ifndef I2C_H_
#define I2C_H_

#include <stdint.h>
#include "stm32f4xx.h"

typedef enum {
	I2C_OK = 0,
	I2C_TIMEOUT,
	I2C_NACK,
	I2C_BUS_ERROR,
	I2C_WRONG_ID		// A chip answered, but it is not the expected one
} i2c_status_t;

void i2c1_init(void);
i2c_status_t i2c1_write_register(uint8_t device_addr,uint8_t reg_addr,uint8_t data);
i2c_status_t i2c1_read_register(uint8_t device_addr,uint8_t reg_addr,uint8_t *data);
i2c_status_t i2c1_read_registers(uint8_t device_addr,uint8_t reg_addr,uint8_t *data,uint8_t length);
i2c_status_t i2c1_probe(uint8_t device_addr);


#endif /* I2C_H_ */
