#ifndef MPU6050_H_
#define MPU6050_H_

#include <stdint.h>
#include "i2c.h"
#include "systick.h"

#define MPU6050_ADDR				0x68U

#define MPU6050_WHO_AM_I			0x75U
#define MPU6050_PWR_MGMT_1			0x6BU
#define MPU6050_CONFIG				0x1AU
#define MPU6050_GYRO_CONFIG			0x1BU
#define MPU6050_ACCEL_CONFIG		0x1CU
#define MPU6050_DATA_START			0x3BU

#define MPU6050_ID					0x75U

#define MPU6050_WAKE				0x01U
#define MPU6050_RESET				0x80U
#define MPU6050_ACCEL_4G			0x08U
#define MPU6050_GYRO_250DPS			0x00U
#define MPU6050_DLPF_44HZ			0x03U

#define MPU6050_ACCEL_SCALE_4G		8192.0f
#define MPU6050_GYRO_SCALE_250DPS	131.0f

// Accel offsets of my board (g), measured flat
#define MPU6050_ACCEL_OFFSET_X		0.0004f
#define MPU6050_ACCEL_OFFSET_Y		-0.0540f
#define MPU6050_ACCEL_OFFSET_Z		0.0789f

i2c_status_t mpu6050_init(void);
i2c_status_t mpu6050_read_id(uint8_t *id);
i2c_status_t mpu6050_read_all(float *ax,float *ay,float *az,
							  float *gx,float *gy,float *gz);
i2c_status_t mpu6050_calibrate_gyro(float *gyro_spread);

#endif
