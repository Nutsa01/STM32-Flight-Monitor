#ifndef FLIGHT_DISPLAY_H_
#define FLIGHT_DISPLAY_H_

#include <stdint.h>
#include "flight_message.h"

void flight_display_init(void);
void flight_display_update(const flight_message_t *message);
void flight_display_set_counters(uint32_t good, uint32_t bad);
void flight_display_no_data(void);

#endif /* FLIGHT_DISPLAY_H_ */
