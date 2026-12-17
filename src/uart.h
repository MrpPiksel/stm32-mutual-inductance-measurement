#ifndef UART_H
#define UART_H

#include <stdint.h>

void uart_init(void);
int  uart_getc(void);                 /* returns -1 if no character available */
void uart_putc(char c);
void uart_puts(const char *s);
void uart_put_int(int32_t v);
void uart_put_fixed(float v, int decimals);

#endif
