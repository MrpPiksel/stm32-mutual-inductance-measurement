/*
 * STEP SQUARE-WAVE TEST: 250 Hz, 50% duty cycle square wave on STEP pins.
 *  - A multimeter (DC V) on the driver's STEP pin should read ~1.6 V
 *    (black probe on DRIVER GND). 0 V means the STEP wire is not reaching the driver.
 *  - Motors rotate slowly (at 1/16 microstepping: theta ~28 deg/s, X ~0.6 mm/s).
 *  - Direction reverses every 5 seconds. LED indicates direction.
 *
 *   make square-flash
 */
#include "regs.h"
#include "system.h"
#include "uart.h"

int main(void)
{
    clock_init();
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    uart_init();

    gpio_mode(GPIOA, 0, GPIO_MODE_OUT);   /* X STEP     A0 */
    gpio_mode(GPIOA, 1, GPIO_MODE_OUT);   /* X DIR      A1 */
    gpio_mode(GPIOA, 4, GPIO_MODE_OUT);   /* X EN       A2 */
    gpio_mode(GPIOA, 5, GPIO_MODE_OUT);   /* LED */
    gpio_mode(GPIOB, 4, GPIO_MODE_OUT);   /* theta STEP D5 */
    gpio_mode(GPIOB, 5, GPIO_MODE_OUT);   /* theta DIR  D4 */
    gpio_mode(GPIOB, 10, GPIO_MODE_OUT);  /* theta EN   D6 */
    gpio_write(GPIOA, 4, 0);              /* enabled */
    gpio_write(GPIOB, 10, 0);

    uart_puts("\n=== STEP SQUARE-WAVE TEST (250 Hz, 50%) ===\n"
              "Driver STEP pin (A0 / D5) should read ~1.6 V DC on a multimeter.\n");

    int dir = 0;
    for (;;) {
        dir = !dir;
        gpio_write(GPIOA, 1, dir);
        gpio_write(GPIOB, 5, dir);
        gpio_write(GPIOA, 5, dir);
        uart_puts(dir ? "dir: forward (LED ON)\n" : "dir: reverse (LED OFF)\n");
        for (int i = 0; i < 1250; i++) {   /* 1250 steps x 4 ms = 5 s */
            gpio_write(GPIOA, 0, 1);
            gpio_write(GPIOB, 4, 1);
            delay_ms(2);
            gpio_write(GPIOA, 0, 0);
            gpio_write(GPIOB, 4, 0);
            delay_ms(2);
        }
    }
}
