#include "watchdog.h"
#include "stm32f4xx.h"

// IWDG keys
#define IWDG_KEY_START			0xCCCCU
#define IWDG_KEY_UNLOCK			0x5555U		// to write PR and RLR
#define IWDG_KEY_FEED			0xAAAAU

// LSI 32 kHz / 32 = 1 count per ms
#define IWDG_PRESCALER_32		3U


void watchdog_init(uint32_t timeout_ms) {

	// Start the watchdog
	IWDG->KR = IWDG_KEY_START;

	// Unlock, then set the timeout
	IWDG->KR = IWDG_KEY_UNLOCK;
	IWDG->PR = IWDG_PRESCALER_32;
	IWDG->RLR = timeout_ms;

	// Wait until the values are loaded
	while (IWDG->SR != 0U) {}

	IWDG->KR = IWDG_KEY_FEED;
}

void watchdog_feed(void) {

	IWDG->KR = IWDG_KEY_FEED;
}
