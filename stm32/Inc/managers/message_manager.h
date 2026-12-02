#ifndef MESSAGE_MANAGER_H_
#define MESSAGE_MANAGER_H_

#include <stdint.h>
#include "sensor_manager.h"
#include "flight_manager.h"
#include "alarm_manager.h"

void message_manager_init(void);
void message_manager_send(uint32_t time_ms,
							const sensor_data_t *data,
							const flight_data_t *flight,
							alarm_t alarm);

#endif /* MESSAGE_MANAGER_H_ */
