#include "systick.h"

// ms since startup
static volatile uint32_t ms_ticks = 0U;

void systick_init(void) {

	// Generate one SysTick interrupt every 1ms
	SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;

	// Clear the current counter value
	SysTick->VAL = 0U;

	// Use CPU clock, enable interrupt, start SysTick
	SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk	|
					SysTick_CTRL_TICKINT_Msk 	|
					SysTick_CTRL_ENABLE_Msk;

}

// Every 1 ms
void SysTick_Handler(void) {
    ms_ticks++;
}

uint32_t systick_millis(void) {
	return ms_ticks;
}

void delay_ms(uint32_t delay) {

	uint32_t start = systick_millis();

	while ((systick_millis() - start) < delay) {}
}
