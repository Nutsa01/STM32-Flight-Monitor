#ifndef SYSTICK_H_
#define SYSTICK_H_

#include "stm32f4xx.h"
#include <stdint.h>


void systick_init(void);
uint32_t systick_millis(void);
void delay_ms(uint32_t delay);

#endif /* SYSTICK_H_ */
