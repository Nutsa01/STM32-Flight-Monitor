#ifndef UART_H_
#define UART_H_

#include "stm32f4xx.h"

void uart2_init(void);
void uart2_write_char(char c);
void uart2_write_string(const char *str);

void uart1_init(void);
uint8_t uart1_write_dma(const char *data, uint16_t length);

#endif /* UART_H_ */
