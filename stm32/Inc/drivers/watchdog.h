#ifndef WATCHDOG_H_
#define WATCHDOG_H_

#include <stdint.h>

void watchdog_init(uint32_t timeout_ms);
void watchdog_feed(void);

#endif /* WATCHDOG_H_ */
