#ifndef ADC_MEAS_H
#define ADC_MEAS_H

#include <stdint.h>

typedef struct {
    uint8_t  ok;        /* 0: ADC/DMA timeout */
    uint8_t  clipped;   /* 1: ADC saturated near rails -> reduce gain or generator amplitude */
    uint16_t raw_min, raw_max;
    float    freq_hz;   /* detected signal frequency */
    float    adc_mv;    /* sine peak amplitude at ADC input [mV] */
    float    v2_mv;     /* coil 2 peak voltage [mV] (= adc_mv / OPAMP_GAIN) */
} meas_t;

void  adc_meas_init(void);
float adc_meas_fs(void);    /* sampling frequency [Hz] */

/* f_lock_hz = 0: full search within SIG_FREQ_HZ +/- SIG_FREQ_SEARCH.
 * f_lock_hz > 0: fine search only within +/-0.5 bin around f_lock_hz
 *                (prevents locking onto a noise peak on weak signals). */
void adc_meas_run(meas_t *out, float f_lock_hz);

#endif
