#ifndef BUZZER_H_
#define BUZZER_H_

#include <stdint.h>
#include "stm32f4xx.h"

void buzzer_init(void);
void buzzer_start(uint32_t frequency);
void buzzer_stop(void);

#endif
