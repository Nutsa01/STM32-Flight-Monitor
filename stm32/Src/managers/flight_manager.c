#include <math.h>
#include <stdint.h>
#include "flight_manager.h"

#define RAD_TO_DEG				57.29578f	// 180 / pi

// Complementary filter, 98 % gyro and 2 % accelerometer
#define ATTITUDE_GYRO_WEIGHT	0.98f

// Max difference from 1 g to trust the accelerometer
#define ACCEL_TRUST_LIMIT_G		0.2f

// Pressure filter
#define PRESSURE_SMOOTHING		0.5f

// Vertical speed from the accelerometer, corrected by the barometer
#define ALTITUDE_GAIN			1.0f
#define VSPEED_GAIN				0.25f
#define BIAS_GAIN				0.05f

#define GRAVITY_MS2				9.81f

// Wait 2 s before setting altitude 0
#define ALTITUDE_WARMUP_SAMPLES	20U

// Standard atmosphere formula
#define ALTITUDE_SCALE_M		44330.0f
#define ALTITUDE_EXPONENT		0.1903f		// 1 / 5.255

static flight_data_t flight;

static uint8_t attitude_started = 0U;
static uint8_t altitude_started = 0U;

static float pressure_filtered;			// hPa
static float pressure_reference;		// hPa at altitude 0
static float accel_bias;				// m/s2, accelerometer offset
static float altitude_fused;			// m, only used for the speed
static uint8_t altitude_samples = 0U;
static uint8_t altitude_ready = 0U;		// warm-up done


// dt in s
void flight_manager_update_attitude(float ax, float ay, float az,
									float gx, float gy, float gz,
									float dt) {

	float roll_accel;
	float pitch_accel;
	float accel_norm;
	float accel_weight;

	// Angles from the accelerometer
	roll_accel  = atan2f(ay, az) * RAD_TO_DEG;
	pitch_accel = atan2f(-ax, sqrtf((ay * ay) + (az * az))) * RAD_TO_DEG;

	// Start from the accelerometer angles
	if (!attitude_started) {
		flight.roll = roll_accel;
		flight.pitch = pitch_accel;
		flight.heading = 0.0f;
		attitude_started = 1U;
		return;
	}

	// Use the accelerometer only if the board is not shaking
	accel_norm = sqrtf((ax * ax) + (ay * ay) + (az * az));

	if (fabsf(accel_norm - 1.0f) < ACCEL_TRUST_LIMIT_G) {
		accel_weight = 1.0f - ATTITUDE_GYRO_WEIGHT;
	} else {
		accel_weight = 0.0f;
	}

	// Mix the gyro and accelerometer angles
	flight.roll  = (1.0f - accel_weight) * (flight.roll + gx * dt)
				 + accel_weight * roll_accel;

	flight.pitch = (1.0f - accel_weight) * (flight.pitch + gy * dt)
				 + accel_weight * pitch_accel;

	// Vertical acceleration
	if (altitude_ready) {

		float roll_rad  = flight.roll / RAD_TO_DEG;
		float pitch_rad = flight.pitch / RAD_TO_DEG;
		float vertical_g;

		vertical_g = (-ax * sinf(pitch_rad))
				   + ( ay * sinf(roll_rad) * cosf(pitch_rad))
				   + ( az * cosf(roll_rad) * cosf(pitch_rad));

		// Get the speed and the altitude from it
		flight.vertical_speed += ((vertical_g - 1.0f) * GRAVITY_MS2 - accel_bias) * dt;
		altitude_fused += flight.vertical_speed * dt;
	}

	// Heading from the gyro only
	flight.heading -= gz * dt;

	// Keep the heading between 0 and 360
	if (flight.heading >= 360.0f) {
		flight.heading -= 360.0f;
	} else if (flight.heading < 0.0f) {
		flight.heading += 360.0f;
	}
}

// dt in s
void flight_manager_update_altitude(float pressure, float dt) {

	float error;

	// Start the filter from the first reading
	if (!altitude_started) {
		pressure_filtered = pressure;
		altitude_started = 1U;
	}

	pressure_filtered += PRESSURE_SMOOTHING * (pressure - pressure_filtered);

	// Set the reference pressure during the first 2 s
	if (altitude_samples < ALTITUDE_WARMUP_SAMPLES) {
		altitude_samples++;
		pressure_reference = pressure_filtered;
		flight.altitude = 0.0f;
		flight.vertical_speed = 0.0f;
		accel_bias = 0.0f;
		altitude_fused = 0.0f;
		return;
	}

	altitude_ready = 1U;

	// Altitude above the reference pressure
	flight.altitude = ALTITUDE_SCALE_M
				  * (1.0f - powf(pressure_filtered / pressure_reference, ALTITUDE_EXPONENT));

	// Correct the speed with the barometer
	error = flight.altitude - altitude_fused;

	altitude_fused        += ALTITUDE_GAIN * error * dt;
	flight.vertical_speed += VSPEED_GAIN * error * dt;
	accel_bias            -= BIAS_GAIN * error * dt;
}

const flight_data_t *flight_manager_get_data(void) {

	return &flight;
}
