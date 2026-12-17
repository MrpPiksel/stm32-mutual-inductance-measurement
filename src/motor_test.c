/*
 * Stepper motor TEST (standalone program separate from main firmware).
 *
 *   make test-flash      -> build and flash
 *
 * On power-up, runs in an infinite loop:
 *   1. Motor X moves +TEST_X_MM forward, pauses, returns (back to start)
 *   2. Motor theta rotates +TEST_T_DEG, pauses, returns
 *   3. Both move forward simultaneously, then return
 * Each step is printed to the serial port (115200); LED lights while moving.
 * Blue button B1: pause / resume (drivers disabled while paused so shafts turn freely).
 *
 * Pinout and mechanical settings are shared with the main firmware (config.h).
 */
#include "regs.h"
#include "system.h"
#include "uart.h"
#include "stepper.h"
#include "config.h"

/* ---- test parameters: safe, small movements ---- */
#define TEST_X_MM        10.0f    /* X back-and-forth distance [mm] */
#define TEST_T_DEG       90.0f    /* theta back-and-forth angle [deg] */
#define TEST_X_SPEED     5.0f     /* mm/s  (normal: X_MAX_SPEED_MM_S) */
#define TEST_T_SPEED     45.0f    /* deg/s */
#define TEST_PAUSE_MS    1000U

#define X_STEPS_PER_MM  ((float)(MOTOR_FULL_STEPS_PER_REV * X_MICROSTEP) / X_LEAD_MM)
#define T_STEPS_PER_DEG ((float)(MOTOR_FULL_STEPS_PER_REV * T_MICROSTEP) * T_GEAR_RATIO / 360.0f)

static stepper_t mx = {
    .tim = TIM2, .max_period_us = 0xFFFFFFFFU,
    .dir_port = GPIOA, .dir_pin = 1,
    .en_port = GPIOA, .en_pin = 4,
    .home_port = GPIOA, .home_pin = 8, .has_home = 0,   /* switches ignored in test */
    .dir_invert = X_DIR_INVERT,
};

static stepper_t mt = {
    .tim = TIM3, .max_period_us = 0xFFFFU,
    .dir_port = GPIOB, .dir_pin = 5,
    .en_port = GPIOB, .en_pin = 10,
    .home_port = GPIOA, .home_pin = 9, .has_home = 0,
    .dir_invert = T_DIR_INVERT,
};

void TIM2_IRQHandler(void) { stepper_isr(&mx); }
void TIM3_IRQHandler(void) { stepper_isr(&mt); }

static int32_t round_i(float v) { return (int32_t)(v >= 0.0f ? v + 0.5f : v - 0.5f); }
static void led(int on) { gpio_write(GPIOA, 5, on); }

/* B1 (active-low) falling edge */
static int button_pressed(void)
{
    static int last = 1;
    static uint32_t t_last;
    int now = gpio_read(GPIOC, 13), ev = 0;
    if (now != last && (millis() - t_last) > 30U) {
        t_last = millis();
        ev = !now;
        last = now;
    }
    return ev;
}

/* If button pressed: pause once motion finishes, wait until pressed again */
static void check_pause(void)
{
    if (!button_pressed())
        return;
    while (mx.busy || mt.busy) { }
    stepper_enable(&mx, 0);
    stepper_enable(&mt, 0);
    led(0);
    uart_puts("\n-- PAUSED (drivers disabled). Press B1 to resume --\n");
    while (!button_pressed()) { }
    uart_puts("-- RESUMED --\n");
}

static void wait_motion(void)
{
    led(1);
    uint32_t t0 = millis();
    while (mx.busy || mt.busy) {
        if ((millis() - t0) > 30000U) {        /* safety: stop if not done in 30 s */
            uart_puts("WARNING: motion timed out, stopping\n");
            stepper_stop(&mx);
            stepper_stop(&mt);
            t0 = millis();
        }
    }
    led(0);
}

static void pause_ms(uint32_t ms)
{
    uint32_t t0 = millis();
    while ((millis() - t0) < ms)
        check_pause();
}

static void report(const char *what)
{
    uart_puts(what);
    uart_puts("   X = ");
    uart_put_fixed((float)mx.pos / X_STEPS_PER_MM, 2);
    uart_puts(" mm (");
    uart_put_int(mx.pos);
    uart_puts(" steps)   theta = ");
    uart_put_fixed((float)mt.pos / T_STEPS_PER_DEG, 2);
    uart_puts(" deg (");
    uart_put_int(mt.pos);
    uart_puts(" steps)\n");
}

static void move(stepper_t *a, int32_t sa, stepper_t *b, int32_t sb, const char *what)
{
    uart_puts(what);
    uart_puts(" ...\n");
    if (a) stepper_move_rel(a, sa);
    if (b) stepper_move_rel(b, sb);
    wait_motion();
    report("   done:");
    pause_ms(TEST_PAUSE_MS);
}

int main(void)
{
    clock_init();

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;

    uart_init();
    gpio_mode(GPIOA, 5, GPIO_MODE_OUT);
    gpio_mode(GPIOC, 13, GPIO_MODE_IN);
    gpio_af(GPIOA, 0, 1);       /* PA0 = TIM2_CH1 -> X STEP */
    gpio_af(GPIOB, 4, 2);       /* PB4 = TIM3_CH1 -> theta STEP */

    stepper_init(&mx);
    stepper_init(&mt);

    float vx = TEST_X_SPEED * X_STEPS_PER_MM, vt = TEST_T_SPEED * T_STEPS_PER_DEG;
    stepper_set_profile(&mx, X_START_SPEED_MM_S * X_STEPS_PER_MM, vx, X_ACCEL_MM_S2 * X_STEPS_PER_MM);
    stepper_set_profile(&mt, T_START_SPEED_DEG_S * T_STEPS_PER_DEG, vt, T_ACCEL_DEG_S2 * T_STEPS_PER_DEG);

    nvic_enable_irq(TIM2_IRQn);
    nvic_enable_irq(TIM3_IRQn);

    int32_t sx = round_i(TEST_X_MM * X_STEPS_PER_MM);
    int32_t st = round_i(TEST_T_DEG * T_STEPS_PER_DEG);

    uart_puts("\n=== STEPPER MOTOR TEST ===\n");
    uart_puts("X: ");
    uart_put_fixed(X_STEPS_PER_MM, 1);
    uart_puts(" steps/mm, test ");
    uart_put_fixed(TEST_X_MM, 1);
    uart_puts(" mm = ");
    uart_put_int(sx);
    uart_puts(" steps\ntheta: ");
    uart_put_fixed(T_STEPS_PER_DEG, 3);
    uart_puts(" steps/deg, test ");
    uart_put_fixed(TEST_T_DEG, 1);
    uart_puts(" deg = ");
    uart_put_int(st);
    uart_puts(" steps\nB1 = pause / resume\n");

    /* blink LED for 3 s before starting */
    for (int i = 0; i < 6; i++) {
        led(i & 1 ? 0 : 1);
        delay_ms(500);
    }

    for (int cycle = 1;; cycle++) {
        uart_puts("\n--- Cycle ");
        uart_put_int(cycle);
        uart_puts(" ---\n");
        move(&mx,  sx, 0, 0, "1) X forward");
        move(&mx, -sx, 0, 0, "2) X back");
        move(&mt,  st, 0, 0, "3) theta forward");
        move(&mt, -st, 0, 0, "4) theta back");
        move(&mx,  sx, &mt,  st, "5) both forward");
        move(&mx, -sx, &mt, -st, "6) both back");
    }
}
