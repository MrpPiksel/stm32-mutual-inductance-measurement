#ifndef STEPPER_H
#define STEPPER_H

#include <stdint.h>
#include "regs.h"

/*
 * Hardware binding and motion state of a stepper motor.
 * STEP pulses are generated in hardware by timer CH1 output (PWM mode 2,
 * pulse at the END of the period). Each update interrupt counts one step
 * and preloads the next period (velocity profile).
 */
typedef struct {
    /* hardware */
    TIM_t   *tim;
    uint32_t max_period_us;     /* 65535 for 16-bit timer */
    GPIO_t  *dir_port;  uint32_t dir_pin;
    GPIO_t  *en_port;   uint32_t en_pin;
    GPIO_t  *home_port; uint32_t home_pin;
    uint8_t  has_home;          /* if home switch exists: stops when pressed in negative direction */
    uint8_t  dir_invert;

    /* motion profile [steps/s], [steps/s^2] */
    float v_start, v_max, accel;

    /* state (shared with ISR) */
    volatile int32_t pos;       /* absolute position [steps] */
    volatile int32_t total;     /* total steps in current move */
    volatile int32_t done;      /* steps completed in current move */
    volatile int8_t  dir;       /* +1 / -1 */
    volatile uint8_t busy;
    volatile uint8_t hit_home;
    volatile uint8_t home_cnt;
    uint8_t enabled;
} stepper_t;

void stepper_init(stepper_t *m);
void stepper_enable(stepper_t *m, int on);
void stepper_set_profile(stepper_t *m, float v_start, float v_max, float accel);
void stepper_move_rel(stepper_t *m, int32_t steps);
void stepper_move_abs(stepper_t *m, int32_t target);
void stepper_stop(stepper_t *m);       /* decelerate to a stop */
int  stepper_home_pressed(const stepper_t *m);
void stepper_isr(stepper_t *m);

#endif
