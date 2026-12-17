/*
 * PIN TEST: STEP and DIR pins are held at OPPOSITE logic levels for 3 s each:
 *     LED ON  : STEP = 3.3 V, DIR = 0 V
 *     LED OFF : STEP = 0 V,   DIR = 3.3 V
 * Measure directly on the DRIVER pins with a multimeter (black probe = DRIVER GND).
 * If readings are inverted, STEP and DIR wires are swapped.
 * EN pins stay low (drivers enabled).
 *
 *   make pin-test-flash
 */
#include "regs.h"
#include "system.h"
#include "uart.h"

static void set_all(int step)
{
    gpio_write(GPIOA, 0, step);    /* X STEP     (A0) */
    gpio_write(GPIOA, 1, !step);   /* X DIR      (A1) */
    gpio_write(GPIOB, 4, step);    /* theta STEP (D5) */
    gpio_write(GPIOB, 5, !step);   /* theta DIR  (D4) */
    gpio_write(GPIOA, 5, step);    /* LED = STEP */
}

int main(void)
{
    clock_init();
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    uart_init();

    const struct { GPIO_t *p; uint32_t pin; } outs[] = {
        { GPIOA, 0 }, { GPIOA, 1 }, { GPIOA, 4 }, { GPIOA, 5 },
        { GPIOB, 4 }, { GPIOB, 5 }, { GPIOB, 10 },
    };
    for (unsigned i = 0; i < sizeof(outs) / sizeof(outs[0]); i++)
        gpio_mode(outs[i].p, outs[i].pin, GPIO_MODE_OUT);

    gpio_write(GPIOA, 4, 0);       /* X EN     (A2) low = enabled */
    gpio_write(GPIOB, 10, 0);      /* theta EN (D6) low = enabled */

    uart_puts("\n=== PIN TEST ===\n"
              "LED ON : STEP (A0, D5) = 3.3 V, DIR (A1, D4) = 0 V\n"
              "LED OFF: STEP = 0 V, DIR = 3.3 V\n"
              "Measure: black probe on DRIVER GND, red probe on DRIVER STEP/DIR pin\n");

    for (;;) {
        set_all(1);
        uart_puts("LED ON  : STEP 3.3 V, DIR 0 V\n");
        delay_ms(3000);
        set_all(0);
        uart_puts("LED OFF : STEP 0 V,   DIR 3.3 V\n");
        delay_ms(3000);
    }
}
