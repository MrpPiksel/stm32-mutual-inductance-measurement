#include "stepper.h"
#include "system.h"
#include "config.h"

#define TICK_HZ        1000000U   /* timer at 1 MHz -> 1 tick = 1 us */
#define MIN_PERIOD_US  (4U * STEP_PULSE_US + 10U)

static void tim_load(TIM_t *t, uint32_t period_us)
{
    /* ARR/CCR1 are preloaded: values take effect at the next update event.
     * PWM mode 2: output is high while CNT >= CCR1 -> pulse at end of period. */
    t->ARR  = period_us - 1U;
    t->CCR1 = period_us - STEP_PULSE_US;
}

/*
 * Period for step i (0-based). Trapezoidal velocity profile:
 *   v = min(v_max, sqrt(v0^2 + 2 a s)),  s = min(steps_taken, steps_remaining)
 * Automatically degenerates to a triangular profile on short moves.
 */
static uint32_t period_for(const stepper_t *m, int32_t i)
{
    int32_t s_acc = i;
    int32_t s_dec = m->total - 1 - i;
    int32_t s = (s_acc < s_dec) ? s_acc : s_dec;
    if (s < 0)
        s = 0;

    float v = __builtin_sqrtf(m->v_start * m->v_start + 2.0f * m->accel * (float)s);
    if (v > m->v_max)
        v = m->v_max;

    uint32_t p = (uint32_t)((float)TICK_HZ / v);
    if (p < MIN_PERIOD_US)
        p = MIN_PERIOD_US;
    if (p > m->max_period_us)
        p = m->max_period_us;
    return p;
}

void stepper_init(stepper_t *m)
{
    TIM_t *t = m->tim;

    gpio_mode(m->dir_port, m->dir_pin, GPIO_MODE_OUT);
    gpio_mode(m->en_port, m->en_pin, GPIO_MODE_OUT);
    m->enabled = 1;
    stepper_enable(m, 0);

    if (m->has_home) {
        gpio_mode(m->home_port, m->home_pin, GPIO_MODE_IN);
        gpio_pull(m->home_port, m->home_pin, GPIO_PULL_UP);
    }

    t->CR1 = 0;
    t->PSC = TIMCLK_HZ / TICK_HZ - 1U;
    t->CCMR1 = TIM_CCMR1_OC1M_PWM2 | TIM_CCMR1_OC1PE;
    t->CCER = TIM_CCER_CC1E;
    tim_load(t, 1000U);
    t->CNT = 0;
    t->EGR = TIM_EGR_UG;
    t->SR = 0;
    t->DIER = TIM_DIER_UIE;
    t->CR1 = TIM_CR1_ARPE | TIM_CR1_URS;  /* URS: UG does not trigger an interrupt */

    m->pos = 0;
    m->busy = 0;
}

void stepper_enable(stepper_t *m, int on)
{
    int level = DRIVER_EN_ACTIVE_LOW ? !on : on;
    gpio_write(m->en_port, m->en_pin, level);
    if (on && !m->enabled)
        delay_ms(5);    /* let driver current and rotor settle */
    m->enabled = (uint8_t)(on != 0);
}

void stepper_set_profile(stepper_t *m, float v_start, float v_max, float accel)
{
    m->v_start = v_start;
    m->v_max = v_max;
    m->accel = accel;
}

int stepper_home_pressed(const stepper_t *m)
{
    return m->has_home && !gpio_read(m->home_port, m->home_pin);  /* active-low */
}

void stepper_move_rel(stepper_t *m, int32_t steps)
{
    TIM_t *t = m->tim;

    if (steps == 0 || m->busy)
        return;

    m->dir = (steps > 0) ? 1 : -1;
    gpio_write(m->dir_port, m->dir_pin, (m->dir > 0) ^ m->dir_invert);
    m->total = (steps > 0) ? steps : -steps;
    m->done = 0;
    m->hit_home = 0;
    m->home_cnt = 0;

    stepper_enable(m, 1);

    t->CR1 &= ~TIM_CR1_CEN;
    t->CNT = 0;
    tim_load(t, period_for(m, 0));
    t->EGR = TIM_EGR_UG;              /* load first period into shadow registers */
    t->SR = 0;
    if (m->total > 1)
        tim_load(t, period_for(m, 1));  /* preload second period */
    m->busy = 1;
    t->CR1 |= TIM_CR1_CEN;
}

void stepper_move_abs(stepper_t *m, int32_t target)
{
    stepper_move_rel(m, target - m->pos);
}

void stepper_stop(stepper_t *m)
{
    irq_disable();
    if (m->busy) {
        /* steps required to decelerate from current speed: s = (v^2 - v0^2) / 2a */
        int32_t i = m->done;
        float vmax2 = m->v_max * m->v_max - m->v_start * m->v_start;
        int32_t n_stop = (int32_t)(vmax2 / (2.0f * m->accel)) + 1;
        int32_t s = (i < n_stop) ? i : n_stop;
        int32_t new_total = i + s + 1;
        if (new_total < m->total)
            m->total = new_total;
    }
    irq_enable();
}

void stepper_isr(stepper_t *m)
{
    TIM_t *t = m->tim;

    if (!(t->SR & TIM_SR_UIF))
        return;
    t->SR = ~TIM_SR_UIF;

    if (!m->busy)
        return;

    /* one period finished = one STEP pulse emitted */
    m->done++;
    m->pos += m->dir;

    int stop = (m->done >= m->total);

    /* stop if home switch is pressed while moving toward home (negative direction).
     * Require 2 consecutive readings for noise immunity. Also acts as a safety limit. */
    if (!stop && m->dir < 0 && m->has_home) {
        if (!gpio_read(m->home_port, m->home_pin)) {
            if (++m->home_cnt >= 2) {
                m->hit_home = 1;
                stop = 1;
            }
        } else {
            m->home_cnt = 0;
        }
    }

    if (stop) {
        /* next period just started and its pulse would occur at the end -> stop counter */
        t->CR1 &= ~TIM_CR1_CEN;
        t->CNT = 0;
        m->busy = 0;
    } else if (m->done + 1 < m->total) {
        tim_load(t, period_for(m, m->done + 1));
    }
}
