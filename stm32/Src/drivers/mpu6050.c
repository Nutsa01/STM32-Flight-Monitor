#include "mpu6050.h"

// 100 samples, 10 ms apart
#define MPU6050_CALIBRATION_SAMPLES		100U
#define MPU6050_CALIBRATION_DELAY_MS	10U

static float gyro_offset_x = 0.0f;
static float gyro_offset_y = 0.0f;
static float gyro_offset_z = 0.0f;


i2c_status_t mpu6050_read_id(uint8_t *id) {
    return i2c1_read_register(MPU6050_ADDR, MPU6050_WHO_AM_I, id);
}

i2c_status_t mpu6050_init(void) {

	uint8_t id;
	i2c_status_t status;

	// Check that the connected chip is the MPU6050
	status = mpu6050_read_id(&id);

	if (status != I2C_OK) {
		return status;
	}

	if (id != MPU6050_ID) {
		return I2C_WRONG_ID;
	}

    // Reset the MPU6050
	status = i2c1_write_register(MPU6050_ADDR,MPU6050_PWR_MGMT_1,MPU6050_RESET);

	if (status != I2C_OK) {
		return status;
	}

    // Give the sensor time to complete the reset
	delay_ms(100);

    // Wake up the MPU6050
	status = i2c1_write_register(MPU6050_ADDR,MPU6050_PWR_MGMT_1,MPU6050_WAKE);

	if (status != I2C_OK) {
		return status;
	}

    // Low-pass filter 44 Hz
	status = i2c1_write_register(MPU6050_ADDR,MPU6050_CONFIG,MPU6050_DLPF_44HZ);

	if (status != I2C_OK) {
		return status;
	}

    // Configure accelerometer range to ±4 g
	status = i2c1_write_register(MPU6050_ADDR,MPU6050_ACCEL_CONFIG,MPU6050_ACCEL_4G);

	if (status != I2C_OK) {
		return status;
	}

    // Configure gyroscope range to ±250 degrees per second
	status = i2c1_write_register(MPU6050_ADDR,MPU6050_GYRO_CONFIG,MPU6050_GYRO_250DPS);

	if (status != I2C_OK) {
		return status;
	}

	return I2C_OK;
}

// Read accel and gyro in one read (bytes 6-7 = temperature, not used)
i2c_status_t mpu6050_read_all(float *ax,float *ay,float *az,
							  float *gx,float *gy,float *gz) {

	uint8_t data[14];

	int16_t ax_raw;
	int16_t ay_raw;
	int16_t az_raw;

	int16_t gx_raw;
	int16_t gy_raw;
	int16_t gz_raw;

	i2c_status_t status;

	status = i2c1_read_registers(MPU6050_ADDR,MPU6050_DATA_START,data,14U);

	if (status != I2C_OK) {
		return status;
	}

    // Combine accelerometer high and low bytes
    ax_raw = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    ay_raw = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    az_raw = (int16_t)(((uint16_t)data[4] << 8) | data[5]);

    // Combine gyroscope high and low bytes
    gx_raw = (int16_t)(((uint16_t)data[8]  << 8) | data[9]);
    gy_raw = (int16_t)(((uint16_t)data[10] << 8) | data[11]);
    gz_raw = (int16_t)(((uint16_t)data[12] << 8) | data[13]);

    // Accelerometer in g, minus the offsets
    *ax = ((float)ax_raw / MPU6050_ACCEL_SCALE_4G) - MPU6050_ACCEL_OFFSET_X;
    *ay = ((float)ay_raw / MPU6050_ACCEL_SCALE_4G) - MPU6050_ACCEL_OFFSET_Y;
    *az = ((float)az_raw / MPU6050_ACCEL_SCALE_4G) - MPU6050_ACCEL_OFFSET_Z;

    // Gyroscope in dps, minus the offsets from the calibration
    *gx = ((float)gx_raw / MPU6050_GYRO_SCALE_250DPS) - gyro_offset_x;
    *gy = ((float)gy_raw / MPU6050_GYRO_SCALE_250DPS) - gyro_offset_y;
    *gz = ((float)gz_raw / MPU6050_GYRO_SCALE_250DPS) - gyro_offset_z;

    return I2C_OK;
}

// Gyro offsets = average over 1 s, gyro_spread tells if the board moved
i2c_status_t mpu6050_calibrate_gyro(float *gyro_spread) {

	float ax;
	float ay;
	float az;
	float gyro[3];

	float sum[3] = {0.0f, 0.0f, 0.0f};
	float minimum[3];
	float maximum[3];

	i2c_status_t status;

    // Clear the previous offsets before starting
	gyro_offset_x = 0.0f;
	gyro_offset_y = 0.0f;
	gyro_offset_z = 0.0f;

	for (uint16_t i = 0; i < MPU6050_CALIBRATION_SAMPLES; i++) {

		status = mpu6050_read_all(&ax,&ay,&az,
								  &gyro[0],&gyro[1],&gyro[2]);

		if (status != I2C_OK) {
			return status;
		}

		for (uint8_t k = 0U; k < 3U; k++) {

			sum[k] += gyro[k];

			if ((i == 0U) || (gyro[k] < minimum[k])) {
				minimum[k] = gyro[k];
			}

			if ((i == 0U) || (gyro[k] > maximum[k])) {
				maximum[k] = gyro[k];
			}
		}

		delay_ms(MPU6050_CALIBRATION_DELAY_MS);
	}

	gyro_offset_x = sum[0] / (float)MPU6050_CALIBRATION_SAMPLES;
	gyro_offset_y = sum[1] / (float)MPU6050_CALIBRATION_SAMPLES;
	gyro_offset_z = sum[2] / (float)MPU6050_CALIBRATION_SAMPLES;

	*gyro_spread = 0.0f;

	for (uint8_t k = 0U; k < 3U; k++) {
		if ((maximum[k] - minimum[k]) > *gyro_spread) {
			*gyro_spread = maximum[k] - minimum[k];
		}
	}

	return I2C_OK;
}
