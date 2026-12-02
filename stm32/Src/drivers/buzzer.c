#include "buzzer.h"
#include "clock.h"

// TIM4 counts at 1 MHz
#define BUZZER_TIMER_HZ		1000000U


void buzzer_init(void) {

	// Enable GPIOB clock
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;

	// Set PB6 to alternate function mode
	GPIOB->MODER &= ~GPIO_MODER_MODER6;
	GPIOB->MODER |=  GPIO_MODER_MODER6_1;

	// Select AF2 for PB6 to connect it to TIM4_CH1
	GPIOB->AFR[0] &= ~(0xFU << (6U * 4U));
	GPIOB->AFR[0] |=  (2U << (6U * 4U));

	// Set PB6 to high speed
	GPIOB->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED6;
	GPIOB->OSPEEDR |=  GPIO_OSPEEDR_OSPEED6_1;


	// Enable TIM4 clock
	RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;

	// 16 MHz / 16 = 1 MHz
	TIM4->PSC = (PCLK1_HZ / BUZZER_TIMER_HZ) - 1U;

	// Set channel 1 to PWM mode 1
	TIM4->CCMR1 &= ~TIM_CCMR1_OC1M;
	TIM4->CCMR1 |=  TIM_CCMR1_OC1M_1;
	TIM4->CCMR1 |=  TIM_CCMR1_OC1M_2;

	// Enable preload for channel 1
	TIM4->CCMR1 |= TIM_CCMR1_OC1PE;

	// Enable TIM4 channel 1 output
	TIM4->CCER |= TIM_CCER_CC1E;

	// Enable auto reload preload
	TIM4->CR1 |= TIM_CR1_ARPE;

	// Start with the buzzer OFF
	TIM4->CCR1 = 0;

	// Update timer registers
	TIM4->EGR |= TIM_EGR_UG;

	// Start TIM4
	TIM4->CR1 |= TIM_CR1_CEN;
}


void buzzer_start(uint32_t frequency) {

	uint32_t period;

	// Avoid dividing by 0
	if (frequency == 0U) {
		buzzer_stop();
		return;
	}

	// ex: 1 MHz / 1000 Hz = 1000 counts
	period = BUZZER_TIMER_HZ / frequency;

	// Set the PWM frequency
	TIM4->ARR = period - 1U;

	// Set duty cycle to 50 %
	TIM4->CCR1 = period / 2U;

	// Update timer with the new values
	TIM4->EGR |= TIM_EGR_UG;
}


void buzzer_stop(void) {

	// Set duty cycle to 0 % to stop the sound
	TIM4->CCR1 = 0U;
}
