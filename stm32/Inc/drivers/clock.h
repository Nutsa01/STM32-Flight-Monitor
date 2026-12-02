#ifndef CLOCK_H_
#define CLOCK_H_

// I don't touch the clock: 16 MHz (HSI) everywhere after reset

#define SYSCLK_HZ			16000000U

// APB1: USART2, I2C1, TIM4
#define PCLK1_HZ			SYSCLK_HZ
#define PCLK1_MHZ			(PCLK1_HZ / 1000000U)

// APB2: USART1
#define PCLK2_HZ			SYSCLK_HZ

#endif /* CLOCK_H_ */
