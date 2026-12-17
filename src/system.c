#include "system.h"

static volatile uint32_t g_ms;

/*
 * HSI (16 MHz) -> PLL -> SYSCLK 84 MHz
 *   PLLM=16 (VCO input 1 MHz), PLLN=336 (VCO 336 MHz), PLLP=4 -> 84 MHz, PLLQ=7
 *   AHB = 84 MHz, APB1 = 42 MHz (max 50), APB2 = 84 MHz
 *   APB1 timer clock = 2 x 42 = 84 MHz (TIM2, TIM3, TIM4)
 * 84 MHz runs at default VOS (scale 2) with 2 Flash wait states.
 */
void clock_init(void)
{
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) { }

    FLASH->ACR = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN | 2U;

    RCC->PLLCFGR = (16U << 0)      /* PLLM */
                 | (336U << 6)     /* PLLN */
                 | (1U << 16)      /* PLLP = 4 */
                 | (0U << 22)      /* source HSI */
                 | (7U << 24);     /* PLLQ */
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) { }

    RCC->CFGR = (0U << 4)          /* HPRE  /1 */
              | (4U << 10)         /* PPRE1 /2 */
              | (0U << 13)         /* PPRE2 /1 */
              | 2U;                /* SW = PLL */
    while (((RCC->CFGR >> 2) & 3U) != 2U) { }

    /* 1 ms SysTick */
    SYSTICK->LOAD = SYSCLK_HZ / 1000U - 1U;
    SYSTICK->VAL = 0;
    SYSTICK->CTRL = 7U;            /* processor clock, interrupt, enable */
}

void SysTick_Handler(void)
{
    g_ms++;
}

uint32_t millis(void)
{
    return g_ms;
}

void delay_ms(uint32_t ms)
{
    uint32_t t0 = g_ms;
    while ((g_ms - t0) < ms) { }
}

void gpio_mode(GPIO_t *port, uint32_t pin, uint32_t mode)
{
    port->MODER = (port->MODER & ~(3U << (pin * 2))) | (mode << (pin * 2));
}

void gpio_pull(GPIO_t *port, uint32_t pin, uint32_t pull)
{
    port->PUPDR = (port->PUPDR & ~(3U << (pin * 2))) | (pull << (pin * 2));
}

void gpio_af(GPIO_t *port, uint32_t pin, uint32_t af)
{
    uint32_t idx = pin >> 3, sh = (pin & 7U) * 4U;
    port->AFR[idx] = (port->AFR[idx] & ~(0xFU << sh)) | (af << sh);
    gpio_mode(port, pin, GPIO_MODE_AF);
    port->OSPEEDR |= (2U << (pin * 2));    /* high speed */
}

void gpio_write(GPIO_t *port, uint32_t pin, int level)
{
    port->BSRR = level ? (1U << pin) : (1U << (pin + 16));
}

int gpio_read(GPIO_t *port, uint32_t pin)
{
    return (port->IDR >> pin) & 1U;
}

/* Calls that the compiler may emit when building with -nostdlib */
void *memset(void *dst, int c, unsigned int n)
{
    unsigned char *p = dst;
    while (n--) *p++ = (unsigned char)c;
    return dst;
}

void *memcpy(void *dst, const void *src, unsigned int n)
{
    unsigned char *d = dst;
    const unsigned char *s = src;
    while (n--) *d++ = *s++;
    return dst;
}
