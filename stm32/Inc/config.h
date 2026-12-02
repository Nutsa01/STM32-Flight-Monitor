#ifndef CONFIG_H_
#define CONFIG_H_

// All the values I can change

// Task periods
#define MPU_PERIOD_MS				10U		// 100 Hz
#define BME_PERIOD_MS				100U	// 10 Hz
#define ALARM_PERIOD_MS				100U	// 10 Hz
#define MESSAGE_PERIOD_MS			50U		// 20 Hz

// Alarms turn ON above the first value and OFF below the second
#define BANK_ON_DEG					45.0f
#define BANK_OFF_DEG				40.0f

#define PITCH_ON_DEG				30.0f
#define PITCH_OFF_DEG				25.0f

#define DESCENT_ON_MS				2.0f
#define DESCENT_OFF_MS				1.5f

#define TEMP_HIGH_ON_C				50.0f
#define TEMP_HIGH_OFF_C				48.0f
#define TEMP_LOW_ON_C				0.0f
#define TEMP_LOW_OFF_C				2.0f

// Redo the gyro calibration if it moved more than this
#define STILL_GYRO_SPREAD_DPS		2.0f
#define CALIBRATION_TRIES			5U

// Failed reads in a row before the sensor is lost
#define SENSOR_FAILS_BEFORE_LOST	5U
#define SENSOR_RETRY_PERIOD_MS		1000U

#define WATCHDOG_TIMEOUT_MS			2000U

#endif /* CONFIG_H_ */
