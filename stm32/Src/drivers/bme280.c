#include "bme280.h"
#include "systick.h"

// Temperature calibration values
static uint16_t dig_T1;
static int16_t  dig_T2;
static int16_t  dig_T3;

// Pressure calibration values
static uint16_t dig_P1;
static int16_t  dig_P2;
static int16_t  dig_P3;
static int16_t  dig_P4;
static int16_t  dig_P5;
static int16_t  dig_P6;
static int16_t  dig_P7;
static int16_t  dig_P8;
static int16_t  dig_P9;

// Humidity calibration values
static uint8_t  dig_H1;
static int16_t  dig_H2;
static uint8_t  dig_H3;
static int16_t  dig_H4;
static int16_t  dig_H5;
static int8_t   dig_H6;

static int32_t t_fine;

static float bme280_compensate_temperature(int32_t temperature_raw);
static float bme280_compensate_pressure(int32_t pressure_raw);
static float bme280_compensate_humidity(uint16_t humidity_raw);

// Helper functions
static i2c_status_t bme280_read_calibration(void);
static i2c_status_t bme280_read_raw(int32_t *temperature_raw, int32_t *pressure_raw, uint16_t *humidity_raw);


i2c_status_t bme280_init(void) {

	i2c_status_t status;

	// Reset the BME280
	status = i2c1_write_register(BME280_ADDR,
								 BME280_RESET_REG,
								 BME280_RESET);

	if (status != I2C_OK) {
		return status;
	}

	// Give the sensor time to complete the reset
	delay_ms(10);

	// Read the factory calibration values
	status = bme280_read_calibration();

	if (status != I2C_OK) {
		return status;
	}

	// Set HUM oversampling to x1
	status = i2c1_write_register(BME280_ADDR,
								 BME280_CTRL_HUM_REG,
								 BME280_HUM_X1);
	if (status != I2C_OK) {
		return status;
	}

	// Standby 0.5 ms, IIR filter x16
	status = i2c1_write_register(BME280_ADDR,
								 BME280_CONFIG_REG,
								 BME280_CONFIG_IIR16);
	if (status != I2C_OK) {
		return status;
	}

	// Temp x2, pressure x16, normal mode
	status = i2c1_write_register(BME280_ADDR,
								 BME280_CTRL_MEAS_REG,
								 BME280_MEAS_T2_P16_NORMAL);
	if (status != I2C_OK) {
		return status;
	}

	// Wait for the first measurement
	delay_ms(60U);

	return I2C_OK;
}

static i2c_status_t bme280_read_raw(int32_t *temperature_raw,
									int32_t *pressure_raw,
									uint16_t *humidity_raw) {

	uint8_t data[8];
	i2c_status_t status;

	// Read pressure, temperature and humidity
	status = i2c1_read_registers(BME280_ADDR,
								 BME280_DATA_START,
								 data,
								 8U);
	if (status != I2C_OK) {
		return status;
	}

	// Combine pressure bytes into a 20-bit value
	*pressure_raw = ((int32_t)data[0] << 12)
				  | ((int32_t)data[1] << 4)
				  | ((int32_t)data[2] >> 4);

	// Combine temperature bytes into a 20-bit value
	*temperature_raw = ((int32_t)data[3] << 12)
					 | ((int32_t)data[4] << 4)
					 | ((int32_t)data[5] >> 4);

	// Combine humidity bytes into a 16-bit value
	*humidity_raw = ((uint16_t)data[6] << 8)
				  | data[7];

	return I2C_OK;

}

i2c_status_t bme280_read(float *temperature,float *pressure,float *humidity) {

	int32_t temperature_raw;
	int32_t pressure_raw;
	uint16_t humidity_raw;

	i2c_status_t status;

	status = bme280_read_raw(&temperature_raw,&pressure_raw,&humidity_raw);

	if (status != I2C_OK) {
		return status;
	}

	// Temperature first, it updates t_fine
	*temperature = bme280_compensate_temperature(temperature_raw);
	// Compensate pressure then convert it from Pa to hPa
	*pressure = bme280_compensate_pressure(pressure_raw) / 100.0f;
	// Compensate humidity, result in %RH
	*humidity = bme280_compensate_humidity(humidity_raw);

	return I2C_OK;
}

// Helper function
static i2c_status_t bme280_read_calibration(void) {

	uint8_t calib1[26];
	uint8_t calib2[7];

	i2c_status_t status;


	// Read temperature, pressure and first humidity calibration values
	status = i2c1_read_registers(BME280_ADDR,
								 BME280_CALIB1_START,
								 calib1,
								 26U);
	if (status != I2C_OK) {
		return status;
	}

	// Temperature calibration
	dig_T1 = (uint16_t)(((uint16_t)calib1[1] << 8) | calib1[0]);
	dig_T2 = (int16_t)(((uint16_t)calib1[3] << 8) | calib1[2]);
	dig_T3 = (int16_t)(((uint16_t)calib1[5] << 8) | calib1[4]);

	// Pressure calibration
	dig_P1 = (uint16_t)(((uint16_t)calib1[7]  << 8) | calib1[6]);
	dig_P2 = (int16_t)(((uint16_t)calib1[9]  << 8) | calib1[8]);
	dig_P3 = (int16_t)(((uint16_t)calib1[11] << 8) | calib1[10]);
	dig_P4 = (int16_t)(((uint16_t)calib1[13] << 8) | calib1[12]);
	dig_P5 = (int16_t)(((uint16_t)calib1[15] << 8) | calib1[14]);
	dig_P6 = (int16_t)(((uint16_t)calib1[17] << 8) | calib1[16]);
	dig_P7 = (int16_t)(((uint16_t)calib1[19] << 8) | calib1[18]);
	dig_P8 = (int16_t)(((uint16_t)calib1[21] << 8) | calib1[20]);
	dig_P9 = (int16_t)(((uint16_t)calib1[23] << 8) | calib1[22]);

	// First humidity calibration value
	dig_H1 = calib1[25];


	// Read the remaining humidity calibration values
	status = i2c1_read_registers(BME280_ADDR,
								 BME280_CALIB2_START,
								 calib2,
								 7U);
	if (status != I2C_OK) {
		return status;
	}

	// Humidity calibration
	dig_H2 = (int16_t)(((uint16_t)calib2[1] << 8) | calib2[0]);
	dig_H3 = calib2[2];
	dig_H4 = (int16_t)(((int16_t)(int8_t)calib2[3] * 16) + (calib2[4] & 0x0FU));
	dig_H5 = (int16_t)(((int16_t)(int8_t)calib2[5] * 16) + (calib2[4] >> 4));
	dig_H6 = (int8_t)calib2[6];


	return I2C_OK;

}

// Compensation formulas from the BME280 datasheet
static float bme280_compensate_temperature(int32_t temperature_raw) {

	int32_t var1;
	int32_t var2;
	int32_t temperature;

	var1 = ((((temperature_raw >> 3) - ((int32_t)dig_T1 << 1)))
			* ((int32_t)dig_T2)) >> 11;

	var2 = (((((temperature_raw >> 4) - ((int32_t)dig_T1))
			* ((temperature_raw >> 4) - ((int32_t)dig_T1))) >> 12)
			* ((int32_t)dig_T3)) >> 14;

	t_fine = var1 + var2;

	temperature = (t_fine * 5 + 128) >> 8;

	return (float)temperature / 100.0f;
}

static float bme280_compensate_pressure(int32_t pressure_raw) {

	int64_t var1;
	int64_t var2;
	int64_t pressure;

	var1 = ((int64_t)t_fine) - 128000;

	var2 = var1 * var1 * (int64_t)dig_P6;
	var2 = var2 + ((var1 * (int64_t)dig_P5) << 17);
	var2 = var2 + (((int64_t)dig_P4) << 35);

	var1 = ((var1 * var1 * (int64_t)dig_P3) >> 8)
		 + ((var1 * (int64_t)dig_P2) << 12);

	var1 = (((((int64_t)1) << 47) + var1)
		 * (int64_t)dig_P1) >> 33;

	// Avoid division by zero
	if (var1 == 0) {
		return 0.0f;
	}

	pressure = 1048576 - pressure_raw;

	pressure = (((pressure << 31) - var2) * 3125) / var1;

	var1 = (((int64_t)dig_P9)
		 * (pressure >> 13)
		 * (pressure >> 13)) >> 25;

	var2 = (((int64_t)dig_P8)
		 * pressure) >> 19;

	pressure = ((pressure + var1 + var2) >> 8)
			 + (((int64_t)dig_P7) << 4);

	// Datasheet result is pressure in Pa multiplied by 256
	return (float)pressure / 256.0f;
}

static float bme280_compensate_humidity(uint16_t humidity_raw) {

	int32_t humidity;

	humidity = t_fine - 76800;

	humidity = (((((int32_t)humidity_raw << 14)
			   - ((int32_t)dig_H4 << 20)
			   - ((int32_t)dig_H5 * humidity)
			   + 16384) >> 15)

			   *

			   (((((((humidity * (int32_t)dig_H6) >> 10)
			   * (((humidity * (int32_t)dig_H3) >> 11) + 32768)) >> 10)
			   + 2097152)
			   * (int32_t)dig_H2 + 8192) >> 14));


	humidity = humidity
			 - (((((humidity >> 15)
			 * (humidity >> 15)) >> 7)
			 * (int32_t)dig_H1) >> 4);


	// Limit humidity to minimum 0 %
	if (humidity < 0) {
		humidity = 0;
	}

	// Limit humidity to maximum 100 %
	if (humidity > 419430400) {
		humidity = 419430400;
	}


	// Convert the datasheet result to %RH
	return (float)(humidity >> 12) / 1024.0f;
}
