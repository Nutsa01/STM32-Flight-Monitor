#include <math.h>
#include "alarm_manager.h"
#include "buzzer.h"
#include "systick.h"
#include "config.h"

// Startup beep
#define STARTUP_BEEP_HZ			2000U
#define STARTUP_BEEP_MS			150U

// Beep pattern: tone, time ON, time OFF
typedef struct {
	uint32_t frequency;		// Hz
	uint16_t on_ms;
	uint16_t off_ms;
} beep_pattern_t;

// Same order as alarm_t
static const beep_pattern_t patterns[] = {
	[ALARM_NONE]        = {    0U,    0U,    0U },
	[ALARM_TEMPERATURE] = { 1500U,  100U, 1900U },	// short chirp every 2 s
	[ALARM_PITCH]       = { 2000U,  200U,  600U },	// slow beeps
	[ALARM_BANK]        = { 2000U,  200U,  200U },	// regular beeps
	[ALARM_DESCENT]     = { 2500U,  100U,  100U },	// fast urgent beeps
	[ALARM_SENSOR_LOST] = {  800U,  500U,  500U },	// low tone
};

// Alarm states
static uint8_t bank_active = 0U;
static uint8_t pitch_active = 0U;
static uint8_t descent_active = 0U;
static uint8_t temp_high_active = 0U;
static uint8_t temp_low_active = 0U;

static alarm_t active_alarm = ALARM_NONE;

static uint8_t buzzer_on = 0U;
static uint32_t phase_start = 0U;

// Helper functions
static uint8_t alarm_check(uint8_t active, float value, float on, float off);
static void alarm_set_active(alarm_t alarm);


void alarm_manager_init(void) {

	buzzer_init();

	// Blocking, only at startup
	buzzer_start(STARTUP_BEEP_HZ);
	delay_ms(STARTUP_BEEP_MS);
	buzzer_stop();
}

// Check every alarm
void alarm_manager_update(const sensor_data_t *data, const flight_data_t *flight) {

	alarm_t alarm = ALARM_NONE;

	if (data->mpu6050_ok) {
		bank_active  = alarm_check(bank_active,  fabsf(flight->roll),  BANK_ON_DEG,  BANK_OFF_DEG);
		pitch_active = alarm_check(pitch_active, fabsf(flight->pitch), PITCH_ON_DEG, PITCH_OFF_DEG);
	}

	if (data->bme280_ok) {

		// Descending means negative vertical speed
		descent_active = alarm_check(descent_active, -flight->vertical_speed,
									 DESCENT_ON_MS, DESCENT_OFF_MS);

		temp_high_active = alarm_check(temp_high_active, data->temperature,
									   TEMP_HIGH_ON_C, TEMP_HIGH_OFF_C);

		// Too cold
		temp_low_active = alarm_check(temp_low_active, -data->temperature,
									  -TEMP_LOW_ON_C, -TEMP_LOW_OFF_C);
	}

	// Check the alarms from lowest to highest priority
	if (temp_high_active || temp_low_active) {
		alarm = ALARM_TEMPERATURE;
	}

	if (pitch_active) {
		alarm = ALARM_PITCH;
	}

	if (bank_active) {
		alarm = ALARM_BANK;
	}

	if (descent_active) {
		alarm = ALARM_DESCENT;
	}

	// Only when the sensor is lost
	if ((data->mpu6050_state != SENSOR_OK) || (data->bme280_state != SENSOR_OK)) {
		alarm = ALARM_SENSOR_LOST;
	}

	alarm_set_active(alarm);
}

// Play the active alarm pattern
void alarm_manager_tick(void) {

	uint32_t now = systick_millis();
	const beep_pattern_t *pattern = &patterns[active_alarm];

	if (active_alarm == ALARM_NONE) {
		return;
	}

	if (buzzer_on) {

		if ((now - phase_start) >= pattern->on_ms) {
			buzzer_stop();
			buzzer_on = 0U;
			phase_start = now;
		}

	} else {

		if ((now - phase_start) >= pattern->off_ms) {
			buzzer_start(pattern->frequency);
			buzzer_on = 1U;
			phase_start = now;
		}
	}
}

alarm_t alarm_manager_get_active(void) {

	return active_alarm;
}


// Helper functions

// Turn ON above on, OFF below off
static uint8_t alarm_check(uint8_t active, float value, float on, float off) {

	if (!active && (value > on)) {
		return 1U;
	}

	if (active && (value < off)) {
		return 0U;
	}

	return active;
}

static void alarm_set_active(alarm_t alarm) {

	if (alarm == active_alarm) {
		return;
	}

	active_alarm = alarm;

	buzzer_stop();
	buzzer_on = 0U;

	// Start the first beep right away
	phase_start = systick_millis() - patterns[alarm].off_ms;
}
