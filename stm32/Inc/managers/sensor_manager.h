#ifndef SENSOR_MANAGER_H_
#define SENSOR_MANAGER_H_

#include <stdint.h>

typedef enum {
	SENSOR_MISSING = 0,		// not found or init failed
	SENSOR_OK,				// reading
	SENSOR_LOST				// stopped answering
} sensor_state_t;

typedef struct {

	// MPU6050 (g and dps)
	float ax;
	float ay;
	float az;

	float gx;
	float gy;
	float gz;

	// BME280
	float temperature;		// C
	float pressure;			// hPa
	float humidity;			// %RH

	// 1 = last read worked
	uint8_t mpu6050_ok;
	uint8_t bme280_ok;

	sensor_state_t mpu6050_state;
	sensor_state_t bme280_state;

} sensor_data_t;

void sensor_manager_init(void);
void sensor_manager_update_mpu6050(void);
void sensor_manager_update_bme280(void);
const sensor_data_t *sensor_manager_get_data(void);

#endif /* SENSOR_MANAGER_H_ */
