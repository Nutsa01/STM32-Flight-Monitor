#ifndef BME280_H_
#define BME280_H_

#include <stdint.h>
#include "i2c.h"

#define BME280_ADDR					0x76U

#define BME280_RESET_REG			0xE0U
#define BME280_CTRL_HUM_REG			0xF2U
#define BME280_CTRL_MEAS_REG		0xF4U
#define BME280_CONFIG_REG			0xF5U
#define BME280_DATA_START			0xF7U

#define BME280_CALIB1_START			0x88U
#define BME280_CALIB2_START			0xE1U

#define BME280_RESET				0xB6U

#define BME280_HUM_X1				0x01U
#define BME280_MEAS_T2_P16_NORMAL	0x57U	// temp x2, pressure x16, normal mode
#define BME280_CONFIG_IIR16			0x10U	// standby 0.5 ms, IIR filter x16

i2c_status_t bme280_init(void);
i2c_status_t bme280_read(float *temperature,float *pressure,float *humidity);

#endif
