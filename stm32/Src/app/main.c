#include <stdio.h>
#include <stdint.h>
#include "config.h"
#include "uart.h"
#include "systick.h"
#include "watchdog.h"
#include "sensor_manager.h"
#include "alarm_manager.h"
#include "flight_manager.h"
#include "message_manager.h"

#define MPU_DT_S			(MPU_PERIOD_MS / 1000.0f)
#define BME_DT_S			(BME_PERIOD_MS / 1000.0f)

int main(void)
{
	uint32_t now;
	uint32_t last_mpu;
	uint32_t last_bme;
	uint32_t last_alarm;
	uint32_t last_message;

	const sensor_data_t *data;
	const flight_data_t *flight;

	uart2_init();
	systick_init();

	printf("\r\nSTM32-Flight-Monitor started\r\n");

	alarm_manager_init();
	sensor_manager_init();
	message_manager_init();

	data = sensor_manager_get_data();
	flight = flight_manager_get_data();

	// Start the watchdog after the sensor init
	watchdog_init(WATCHDOG_TIMEOUT_MS);

	last_mpu = systick_millis();
	last_bme = last_mpu;
	last_alarm = last_mpu;
	last_message = last_mpu;

	while (1) {

		watchdog_feed();

		now = systick_millis();

		// Run each task when its period is over
		if ((now - last_mpu) >= MPU_PERIOD_MS) {
			last_mpu += MPU_PERIOD_MS;

			sensor_manager_update_mpu6050();

			if (data->mpu6050_ok) {
				flight_manager_update_attitude(data->ax, data->ay, data->az,
											   data->gx, data->gy, data->gz,
											   MPU_DT_S);
			}
		}

		if ((now - last_bme) >= BME_PERIOD_MS) {
			last_bme += BME_PERIOD_MS;

			sensor_manager_update_bme280();

			if (data->bme280_ok) {
				flight_manager_update_altitude(data->pressure, BME_DT_S);
			}
		}

		if ((now - last_alarm) >= ALARM_PERIOD_MS) {
			last_alarm += ALARM_PERIOD_MS;

			alarm_manager_update(data, flight);
		}

		alarm_manager_tick();

		if ((now - last_message) >= MESSAGE_PERIOD_MS) {
			last_message += MESSAGE_PERIOD_MS;

			message_manager_send(now, data, flight, alarm_manager_get_active());
		}
	}
}
