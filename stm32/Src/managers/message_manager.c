#include <stdio.h>
#include <math.h>
#include "message_manager.h"
#include "uart.h"

// Longest message is about 80 chars
#define MESSAGE_BUFFER_SIZE	128U

// Status field bits
#define STATUS_MPU6050_OK		(1U << 0)
#define STATUS_BME280_OK		(1U << 1)

static uint8_t message_checksum(const char *text);
static float message_clean_zero(float value, float resolution);


// USART1 goes to the ESP32
void message_manager_init(void) {

	uart1_init();
}

// $FLT,time,roll,pitch,hdg,alt,vs,temp,press,status,alarm*CS
void message_manager_send(uint32_t time_ms,
							const sensor_data_t *data,
							const flight_data_t *flight,
							alarm_t alarm) {

	char body[MESSAGE_BUFFER_SIZE];
	char frame[MESSAGE_BUFFER_SIZE + 8U];		// body + "$", "*CS", "\r\n"

	unsigned int heading_deg;
	unsigned int status = 0U;
	int length;
	int frame_length;

	// Round the heading to 0-359
	heading_deg = (unsigned int)(flight->heading + 0.5f) % 360U;

	if (data->mpu6050_ok) {
		status |= STATUS_MPU6050_OK;
	}

	if (data->bme280_ok) {
		status |= STATUS_BME280_OK;
	}

	// Build the part between $ and *
	length = snprintf(body, sizeof(body),
					  "FLT,%lu,%.1f,%.1f,%u,%.2f,%.2f,%.2f,%.2f,%u,%u",
					  (unsigned long)time_ms,
					  message_clean_zero(flight->roll, 0.1f),
					  message_clean_zero(flight->pitch, 0.1f),
					  heading_deg,
					  message_clean_zero(flight->altitude, 0.01f),
					  message_clean_zero(flight->vertical_speed, 0.01f),
					  data->temperature, data->pressure,
					  status, (unsigned int)alarm);

	// Don't send it if it doesn't fit
	if ((length < 0) || (length >= (int)sizeof(body))) {
		return;
	}

	frame_length = snprintf(frame, sizeof(frame), "$%s*%02X\r\n", body, message_checksum(body));

	// Send to the PC
	uart2_write_string(frame);

	// Send to the ESP32
	(void)uart1_write_dma(frame, (uint16_t)frame_length);
}


// Helper functions

// Checksum, XOR of every char between $ and *
static uint8_t message_checksum(const char *text) {

	uint8_t checksum = 0U;

	while (*text != '\0') {
		checksum ^= (uint8_t)*text;
		text++;
	}

	return checksum;
}

// Replace tiny values with 0
static float message_clean_zero(float value, float resolution) {

	if (fabsf(value) < (resolution / 2.0f)) {
		return 0.0f;
	}

	return value;
}
