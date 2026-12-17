#ifndef SYSTEM_H
#define SYSTEM_H

#include "regs.h"

#define SYSCLK_HZ    84000000U
#define APB1_HZ      42000000U
#define APB2_HZ      84000000U
#define TIMCLK_HZ    84000000U   /* APB1 timer clock (APB1 prescaler != 1 -> x2) */

void clock_init(void);
uint32_t millis(void);
void delay_ms(uint32_t ms);

void gpio_mode(GPIO_t *port, uint32_t pin, uint32_t mode);
void gpio_pull(GPIO_t *port, uint32_t pin, uint32_t pull);
void gpio_af(GPIO_t *port, uint32_t pin, uint32_t af);
void gpio_write(GPIO_t *port, uint32_t pin, int level);
int  gpio_read(GPIO_t *port, uint32_t pin);

#endif
