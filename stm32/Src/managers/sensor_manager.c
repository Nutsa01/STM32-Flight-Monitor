#include <stdio.h>
#include "sensor_manager.h"
#include "config.h"
#include "i2c.h"
#include "systick.h"
#include "mpu6050.h"
#include "bme280.h"

static sensor_data_t data;

// Failed reads in a row
static uint8_t mpu6050_fails = 0U;
static uint8_t bme280_fails = 0U;

static uint32_t mpu6050_last_retry = 0U;
static uint32_t bme280_last_retry = 0U;

// Calibrate the gyro only once
static uint8_t mpu6050_calibrated = 0U;

// Helper functions
static void sensor_manager_start_mpu6050(uint8_t calibration_tries);
static void sensor_manager_start_bme280(void);
static uint8_t sensor_manager_retry_due(uint32_t *last_retry);


void sensor_manager_init(void) {

	i2c1_init();

	// Let the sensors power up
	delay_ms(100U);

	data.mpu6050_state = SENSOR_MISSING;
	data.bme280_state = SENSOR_MISSING;

	if (i2c1_probe(MPU6050_ADDR) == I2C_OK) {
		sensor_manager_start_mpu6050(CALIBRATION_TRIES);
	} else {
		printf("MPU6050 not found\r\n");
	}

	if (i2c1_probe(BME280_ADDR) == I2C_OK) {
		sensor_manager_start_bme280();
	} else {
		printf("BME280 not found\r\n");
	}

	mpu6050_last_retry = systick_millis();
	bme280_last_retry = mpu6050_last_retry;

	printf("\r\n");
}

void sensor_manager_update_mpu6050(void) {

	i2c_status_t status;

	// Sensor not working, retry every second
	if (data.mpu6050_state != SENSOR_OK) {

		data.mpu6050_ok = 0U;

		if (sensor_manager_retry_due(&mpu6050_last_retry) && (i2c1_probe(MPU6050_ADDR) == I2C_OK)) {

			// Try the calibration only once
			sensor_manager_start_mpu6050(1U);

			if (data.mpu6050_state == SENSOR_OK) {
				printf("MPU6050 back\r\n");
			}
		}
		return;
	}

	status = mpu6050_read_all(&data.ax, &data.ay, &data.az,
							  &data.gx, &data.gy, &data.gz);

	if (status == I2C_OK) {
		data.mpu6050_ok = 1U;
		mpu6050_fails = 0U;
		return;
	}

	// Mark the sensor lost after a few failed reads
	data.mpu6050_ok = 0U;
	mpu6050_fails++;

	if (mpu6050_fails >= SENSOR_FAILS_BEFORE_LOST) {
		data.mpu6050_state = SENSOR_LOST;
		mpu6050_last_retry = systick_millis();
		printf("MPU6050 lost (I2C error %u)\r\n", (unsigned int)status);
	}
}

// Same as the MPU6050
void sensor_manager_update_bme280(void) {

	i2c_status_t status;

	if (data.bme280_state != SENSOR_OK) {

		data.bme280_ok = 0U;

		if (sensor_manager_retry_due(&bme280_last_retry) && (i2c1_probe(BME280_ADDR) == I2C_OK)) {

			sensor_manager_start_bme280();

			if (data.bme280_state == SENSOR_OK) {
				printf("BME280 back\r\n");
			}
		}
		return;
	}

	status = bme280_read(&data.temperature, &data.pressure, &data.humidity);

	if (status == I2C_OK) {
		data.bme280_ok = 1U;
		bme280_fails = 0U;
		return;
	}

	data.bme280_ok = 0U;
	bme280_fails++;

	if (bme280_fails >= SENSOR_FAILS_BEFORE_LOST) {
		data.bme280_state = SENSOR_LOST;
		bme280_last_retry = systick_millis();
		printf("BME280 lost (I2C error %u)\r\n", (unsigned int)status);
	}
}

const sensor_data_t *sensor_manager_get_data(void) {

	return &data;
}


// Helper functions

static void sensor_manager_start_mpu6050(uint8_t calibration_tries) {

	float gyro_spread;
	i2c_status_t status;

	status = mpu6050_init();

	if (status != I2C_OK) {
		printf("MPU6050 init failed (I2C error %u)\r\n", (unsigned int)status);
		return;
	}

	printf("MPU6050 init OK\r\n");

	if (!mpu6050_calibrated) {

		printf("Calibrating gyro, keep still...\r\n");

		for (uint8_t attempt = 1U; attempt <= calibration_tries; attempt++) {

			status = mpu6050_calibrate_gyro(&gyro_spread);

			if (status != I2C_OK) {
				printf("Gyro calibration failed (I2C error %u)\r\n", (unsigned int)status);
				return;
			}

			mpu6050_calibrated = 1U;

			if (gyro_spread < STILL_GYRO_SPREAD_DPS) {
				printf("Gyro calibration OK\r\n");
				break;
			}

			printf("Board moved (%.1f dps), try %u/%u\r\n",
				   gyro_spread, attempt, calibration_tries);
		}
	}

	data.mpu6050_state = SENSOR_OK;
	mpu6050_fails = 0U;
}

static void sensor_manager_start_bme280(void) {

	i2c_status_t status;

	status = bme280_init();

	if (status != I2C_OK) {
		printf("BME280 init failed (I2C error %u)\r\n", (unsigned int)status);
		return;
	}

	printf("BME280 init OK\r\n");

	data.bme280_state = SENSOR_OK;
	bme280_fails = 0U;
}

static uint8_t sensor_manager_retry_due(uint32_t *last_retry) {

	uint32_t now = systick_millis();

	if ((now - *last_retry) >= SENSOR_RETRY_PERIOD_MS) {
		*last_retry = now;
		return 1U;
	}

	return 0U;
}
