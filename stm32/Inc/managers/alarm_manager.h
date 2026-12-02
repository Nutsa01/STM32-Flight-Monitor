#ifndef ALARM_MANAGER_H_
#define ALARM_MANAGER_H_

#include "sensor_manager.h"
#include "flight_manager.h"

// Alarms, from lowest to highest priority
typedef enum {
	ALARM_NONE = 0,
	ALARM_TEMPERATURE,
	ALARM_PITCH,
	ALARM_BANK,
	ALARM_DESCENT,
	ALARM_SENSOR_LOST
} alarm_t;

void alarm_manager_init(void);
void alarm_manager_update(const sensor_data_t *data, const flight_data_t *flight);
void alarm_manager_tick(void);
alarm_t alarm_manager_get_active(void);

#endif /* ALARM_MANAGER_H_ */
