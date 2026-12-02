#include "uart.h"


// printf sends each char to USART2
int __io_putchar(int ch)
{
    uart2_write_char((char)ch);

    return ch;
}
