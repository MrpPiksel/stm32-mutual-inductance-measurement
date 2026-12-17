/*
 * USART2: PA2 = TX, PA3 = RX (AF7). Connected to the ST-LINK virtual COM port
 * on the Nucleo board for serial terminal communication over USB (115200 8N1).
 */
#include "uart.h"
#include "system.h"
#include "config.h"

#define RX_BUF_SIZE 64U   /* power of 2 */

static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint32_t rx_head, rx_tail;

void uart_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    gpio_af(GPIOA, 2, 7);
    gpio_af(GPIOA, 3, 7);
    gpio_pull(GPIOA, 3, GPIO_PULL_UP);

    USART2->BRR = (APB1_HZ + UART_BAUD / 2U) / UART_BAUD;
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    nvic_enable_irq(USART2_IRQn);
}

void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t c = (uint8_t)USART2->DR;       /* reading DR clears RXNE/ORE */
        uint32_t next = (rx_head + 1U) & (RX_BUF_SIZE - 1U);
        if (next != rx_tail) {
            rx_buf[rx_head] = c;
            rx_head = next;
        }
    }
}

int uart_getc(void)
{
    if (rx_tail == rx_head)
        return -1;
    int c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1U) & (RX_BUF_SIZE - 1U);
    return c;
}

void uart_putc(char c)
{
    while (!(USART2->SR & USART_SR_TXE)) { }
    USART2->DR = (uint8_t)c;
}

void uart_puts(const char *s)
{
    while (*s) {
        if (*s == '\n')
            uart_putc('\r');
        uart_putc(*s++);
    }
}

void uart_put_int(int32_t v)
{
    char buf[12];
    int i = 0;
    uint32_t u;

    if (v < 0) {
        uart_putc('-');
        u = (uint32_t)(-(v + 1)) + 1U;
    } else {
        u = (uint32_t)v;
    }
    do {
        buf[i++] = (char)('0' + u % 10U);
        u /= 10U;
    } while (u);
    while (i--)
        uart_putc(buf[i]);
}

/* Prints a float with a fixed number of decimal places (avoids printf/newlib) */
void uart_put_fixed(float v, int decimals)
{
    int32_t scale = 1;
    for (int i = 0; i < decimals; i++)
        scale *= 10;

    if (v < 0.0f) {
        uart_putc('-');
        v = -v;
    }
    int32_t n = (int32_t)(v * (float)scale + 0.5f);
    uart_put_int(n / scale);
    if (decimals > 0) {
        uart_putc('.');
        int32_t frac = n % scale;
        for (int32_t d = scale / 10; d > 0; d /= 10) {
            uart_putc((char)('0' + frac / d));
            frac %= d;
        }
    }
}
