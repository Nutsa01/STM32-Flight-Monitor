#include <string.h>
#include "uart.h"
#include "clock.h"

#define UART2_BAUDRATE 	115200U

// USART2 TX ring buffer, head = next char to write, tail = next char to send
#define UART2_TX_BUFFER_SIZE 	512U

static volatile char tx_buffer[UART2_TX_BUFFER_SIZE];
static volatile uint16_t tx_head = 0U;
static volatile uint16_t tx_tail = 0U;

// USART1 to the ESP32, sent with the DMA
#define UART1_BAUDRATE			115200U
#define UART1_DMA_BUFFER_SIZE	136U
#define UART1_DMA_CHANNEL		4U

static char uart1_dma_buffer[UART1_DMA_BUFFER_SIZE];
static volatile uint8_t uart1_dma_busy = 0U;

static void uart2_gpio_init(void);
static void uart1_gpio_init(void);
static void uart1_dma_init(void);
static uint32_t uart_baudrate_divider(uint32_t peripheral_clock,uint32_t baudrate);

/*
 * GPIOA is part of AHB1
 * UART2 is part of APB1
 * PA2 AF07 is TX pin
 * PA3 AF07 is RX pin
 */

void uart2_init(void) {

	// Initializing PA2 and PA3 for UART2
	uart2_gpio_init();

	// Enabling clock for UART2
	RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    // 8 data bits
    USART2->CR1 &= ~USART_CR1_M;
    // No parity
    USART2->CR1 &= ~USART_CR1_PCE;
    // 1 stop bit
    USART2->CR2 &= ~USART_CR2_STOP;
    // Oversampling by 16
    USART2->CR1 &= ~USART_CR1_OVER8;

	// Configure baud rate
    USART2->BRR = uart_baudrate_divider(PCLK1_HZ,UART2_BAUDRATE);

	// Enable transmitter
	USART2->CR1 |= 	USART_CR1_TE;
	// Enable receiver
	USART2->CR1 |=	USART_CR1_RE;
	// Enable USART
	USART2->CR1 |=	USART_CR1_UE;

	// Enable USART2 interrupt in the NVIC
	NVIC_EnableIRQ(USART2_IRQn);
}

void uart2_write_char(char c) {

	uint16_t next = (tx_head + 1U) % UART2_TX_BUFFER_SIZE;

	// Wait if the buffer is full
	while (next == tx_tail) {}

	// Put the character in the buffer, then move the head
	tx_buffer[tx_head] = c;
	tx_head = next;

	// Turn on the TXE interrupt
	USART2->CR1 |= USART_CR1_TXEIE;
}
void uart2_write_string(const char *str) {

	 // Send characters one at a time until the null is reached
	while (*str != '\0') {
		uart2_write_char(*str);
		str++;
	}
}
// Send the next char, or stop when the buffer is empty
void USART2_IRQHandler(void) {

	if ((USART2->CR1 & USART_CR1_TXEIE) && (USART2->SR & USART_SR_TXE)) {

		if (tx_head == tx_tail) {
			USART2->CR1 &= ~USART_CR1_TXEIE;
		} else {
			USART2->DR = (uint8_t)tx_buffer[tx_tail];
			tx_tail = (tx_tail + 1U) % UART2_TX_BUFFER_SIZE;
		}
	}
}

/*
 * USART1 is part of APB2
 * PA9 AF07 is TX pin  (D8 on the Nucleo)
 * PA10 AF07 is RX pin (D2 on the Nucleo)
 */

void uart1_init(void) {

	// Initializing PA9 and PA10 for USART1
	uart1_gpio_init();

	// Enabling clock for USART1
	RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

	// 8 data bits, no parity, 1 stop bit, oversampling by 16
	USART1->CR1 &= ~(USART_CR1_M | USART_CR1_PCE | USART_CR1_OVER8);
	USART1->CR2 &= ~USART_CR2_STOP;

	// Configure baud rate
	USART1->BRR = uart_baudrate_divider(PCLK2_HZ,UART1_BAUDRATE);

	// Enable DMA for TX
	USART1->CR3 |= USART_CR3_DMAT;

	// Enable transmitter, receiver and USART
	USART1->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

	uart1_dma_init();
}

// Returns 1 if the sending started, 0 if the DMA is still busy
uint8_t uart1_write_dma(const char *data, uint16_t length) {

	if (uart1_dma_busy || (length > UART1_DMA_BUFFER_SIZE)) {
		return 0U;
	}

	// Copy the message into the DMA buffer
	memcpy(uart1_dma_buffer, data, length);
	uart1_dma_busy = 1U;

	// Clear the old flags
	DMA2->HIFCR = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7
				| DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;

	// Set the source and the number of bytes
	DMA2_Stream7->M0AR = (uint32_t)uart1_dma_buffer;
	DMA2_Stream7->NDTR = length;

	// Start the DMA
	DMA2_Stream7->CR |= DMA_SxCR_EN;

	return 1U;
}

// Transfer complete
void DMA2_Stream7_IRQHandler(void) {

	if (DMA2->HISR & DMA_HISR_TCIF7) {
		DMA2->HIFCR = DMA_HIFCR_CTCIF7;
		uart1_dma_busy = 0U;
	}
}

// Helper functions

static void uart2_gpio_init(void) {

	/* PA2/PA3 must use AF7 to connect the GPIO pins internally
	 * to the USART2 peripheral.
	 */

	// Enabling clock for GPIOA
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
	// Set up PA2 to AF
	GPIOA->MODER &=~ GPIO_MODER_MODER2;
	GPIOA->MODER |=  GPIO_MODER_MODER2_1;
	// Set up AF to 7 for PA2
	GPIOA->AFR[0] &=~ GPIO_AFRL_AFRL2;
	GPIOA->AFR[0] |=  GPIO_AFRL_AFRL2_0
					| GPIO_AFRL_AFRL2_1
					| GPIO_AFRL_AFRL2_2;

	// Set up PA3 to AF
	GPIOA->MODER &=~ GPIO_MODER_MODER3;
	GPIOA->MODER |=  GPIO_MODER_MODER3_1;
	// Set up AF to 7 for PA3
	GPIOA->AFR[0] &=~ GPIO_AFRL_AFRL3;
	GPIOA->AFR[0] |=  GPIO_AFRL_AFRL3_0
					| GPIO_AFRL_AFRL3_1
					| GPIO_AFRL_AFRL3_2;

}
static void uart1_gpio_init(void) {

	/* PA9/PA10 must use AF7 to connect the GPIO pins internally
	 * to the USART1 peripheral.
	 */

	// Enabling clock for GPIOA
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
	// Set up PA9 to AF
	GPIOA->MODER &=~ GPIO_MODER_MODER9;
	GPIOA->MODER |=  GPIO_MODER_MODER9_1;
	// Set up AF to 7 for PA9 (pins 8-15 are in AFR[1])
	GPIOA->AFR[1] &=~ GPIO_AFRH_AFSEL9;
	GPIOA->AFR[1] |=  GPIO_AFRH_AFSEL9_0
					| GPIO_AFRH_AFSEL9_1
					| GPIO_AFRH_AFSEL9_2;

	// Set up PA10 to AF
	GPIOA->MODER &=~ GPIO_MODER_MODER10;
	GPIOA->MODER |=  GPIO_MODER_MODER10_1;
	// Set up AF to 7 for PA10
	GPIOA->AFR[1] &=~ GPIO_AFRH_AFSEL10;
	GPIOA->AFR[1] |=  GPIO_AFRH_AFSEL10_0
					| GPIO_AFRH_AFSEL10_1
					| GPIO_AFRH_AFSEL10_2;
}

// USART1 TX = DMA2 Stream 7 Channel 4
static void uart1_dma_init(void) {

	// Enabling clock for DMA2
	RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;

	// Channel 4, memory to peripheral, interrupt when done
	DMA2_Stream7->CR = (UART1_DMA_CHANNEL << DMA_SxCR_CHSEL_Pos)
					 | DMA_SxCR_MINC
					 | DMA_SxCR_DIR_0
					 | DMA_SxCR_TCIE;

	// Destination is USART1 DR
	DMA2_Stream7->PAR = (uint32_t)&USART1->DR;

	// Enable DMA2 Stream 7 interrupt in the NVIC
	NVIC_EnableIRQ(DMA2_Stream7_IRQn);
}

static uint32_t uart_baudrate_divider(uint32_t peripheral_clock,uint32_t baudrate) {

	// Round to the nearest value

	return (peripheral_clock + (baudrate / 2U)) / baudrate;

}
