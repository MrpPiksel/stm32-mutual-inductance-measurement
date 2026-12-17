/*
 * V2 measurement: ADC1 (PB0 = ADC1_IN8) + DMA2 Stream0.
 *
 * Sampling: ADC runs in continuous mode with no timer trigger. Each conversion
 * takes exactly (SMP + 12) ADC clocks, so the sample rate is deterministic:
 *     ADCCLK = 84 MHz / 4 = 21 MHz,  SMP = 144 cycles
 *     fs = 21 MHz / 156 = 134 615 samples/s
 *
 * Amplitude: since there is no shared clock reference between the signal generator
 * and the STM32, amplitude is extracted with a Hann-windowed DFT. First a coarse
 * peak search is run around SIG_FREQ_HZ in half-bin steps, followed by a fine
 * search around the peak in 1/16-bin steps. Out-of-band noise is rejected; with
 * 8192 samples and 4 averaged captures, sub-LSB amplitudes can be resolved.
 */
#include "adc_meas.h"
#include "regs.h"
#include "system.h"
#include "config.h"

#define N            MEAS_N_SAMPLES
#define SMP_CODE     6U          /* 144 cycles */
#define SMP_CYCLES   144U
#define ADC_CH       8U          /* PB0 */
#define ADCCLK_HZ    (APB2_HZ / 4U)
#define FS_HZ        ((float)ADCCLK_HZ / (float)(SMP_CYCLES + 12U))
#define PI_F         3.14159265358979f

static uint16_t raw[N];
static float    y[N];            /* windowed, zero-mean samples */

float adc_meas_fs(void) { return FS_HZ; }

/* sin/cos for |x| <= pi (no libm). 17th-order Taylor series: error < 2e-7 */
static void sincos_f(float x, float *s, float *c)
{
    float x2 = x * x, sn = x, cs = 1.0f, t = x, u = 1.0f;
    for (int k = 1; k <= 8; k++) {
        u *= -x2 / (float)((2 * k - 1) * (2 * k));
        t *= -x2 / (float)((2 * k) * (2 * k + 1));
        cs += u;
        sn += t;
    }
    *s = sn;
    *c = cs;
}

void adc_meas_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_DMA2EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;

    gpio_mode(GPIOB, 0, GPIO_MODE_AN);

    ADC_CCR = ADC_CCR_ADCPRE_DIV4;              /* 21 MHz (max 36 MHz) */
    ADC1->CR1 = 0;                              /* 12-bit, no scan */
    ADC1->CR2 = 0;
    ADC1->SMPR2 = SMP_CODE << (3U * ADC_CH);
    ADC1->SQR1 = 0;                             /* 1 conversion */
    ADC1->SQR3 = ADC_CH;
}

/* Captures N samples into raw[]. Returns 0 on success, -1 on timeout */
static int acquire(void)
{
    ADC1->CR2 = 0;
    DMA2_S0->CR = 0;
    while (DMA2_S0->CR & DMA_SxCR_EN) { }
    DMA2->LIFCR = DMA_LIFCR_ALL0;

    DMA2_S0->PAR  = (uint32_t)&ADC1->DR;
    DMA2_S0->M0AR = (uint32_t)raw;
    DMA2_S0->NDTR = N;
    DMA2_S0->FCR  = 0;                          /* direct mode */
    DMA2_S0->CR   = DMA_SxCR_MSIZE16 | DMA_SxCR_PSIZE16 | DMA_SxCR_MINC | DMA_SxCR_EN;

    ADC1->SR = 0;
    ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_CONT | ADC_CR2_DMA;
    for (volatile int i = 0; i < 300; i++) { }  /* tSTAB ~3 us */
    ADC1->CR2 |= ADC_CR2_SWSTART;

    uint32_t t0 = millis();
    int r = 0;
    while (!(DMA2->LISR & DMA_LISR_TCIF0)) {
        if ((DMA2->LISR & DMA_LISR_TEIF0) || (millis() - t0) > 500U) {
            r = -1;
            break;
        }
    }
    ADC1->CR2 = 0;                              /* turn off ADC (also clears OVR state) */
    DMA2_S0->CR = 0;
    return r;
}

/* DFT magnitude |Y(f)| at frequency f using a phasor rotator (renormalized every 256 samples) */
static float dft_mag(float f)
{
    float s, c;
    sincos_f(2.0f * PI_F * f / FS_HZ, &s, &c);
    float pr = 1.0f, pi = 0.0f, re = 0.0f, im = 0.0f;
    for (int n = 0; n < N; n++) {
        re += y[n] * pr;
        im -= y[n] * pi;
        float t = pr * c - pi * s;
        pi = pi * c + pr * s;
        pr = t;
        if ((n & 255) == 255) {
            float g = 1.0f / __builtin_sqrtf(pr * pr + pi * pi);
            pr *= g;
            pi *= g;
        }
    }
    return __builtin_sqrtf(re * re + im * im);
}

/* Subtract mean, apply periodic Hann window, and update min/max */
static void prepare(uint16_t *mn, uint16_t *mx)
{
    uint32_t sum = 0;
    for (int n = 0; n < N; n++) {
        uint16_t v = raw[n];
        sum += v;
        if (v < *mn) *mn = v;
        if (v > *mx) *mx = v;
    }
    float mean = (float)sum / (float)N;

    float s, c;
    sincos_f(2.0f * PI_F / (float)N, &s, &c);
    float pr = 1.0f, pi = 0.0f;
    for (int n = 0; n < N; n++) {
        y[n] = (0.5f - 0.5f * pr) * ((float)raw[n] - mean);
        float t = pr * c - pi * s;
        pi = pi * c + pr * s;
        pr = t;
        if ((n & 255) == 255) {
            float g = 1.0f / __builtin_sqrtf(pr * pr + pi * pi);
            pr *= g;
            pi *= g;
        }
    }
}

void adc_meas_run(meas_t *o, float f_lock_hz)
{
    const float bin = FS_HZ / (float)N;
    float amp_sum = 0.0f, f_sum = 0.0f;
    uint16_t mn = 0xFFFF, mx = 0;

    o->ok = 0;
    for (int a = 0; a < MEAS_AVG; a++) {
        if (acquire() != 0)
            return;
        prepare(&mn, &mx);

        float f_best, m_best = -1.0f;
        if (f_lock_hz > 0.0f) {
            f_best = f_lock_hz;
        } else {
            /* coarse search: half-bin steps */
            float f_lo = SIG_FREQ_HZ * (1.0f - SIG_FREQ_SEARCH);
            float f_hi = SIG_FREQ_HZ * (1.0f + SIG_FREQ_SEARCH);
            if (f_lo < 2.0f * bin) f_lo = 2.0f * bin;
            if (f_hi > 0.5f * FS_HZ - 2.0f * bin) f_hi = 0.5f * FS_HZ - 2.0f * bin;
            f_best = f_lo;
            for (float f = f_lo; f <= f_hi; f += 0.5f * bin) {
                float m = dft_mag(f);
                if (m > m_best) { m_best = m; f_best = f; }
            }
        }
        /* fine search: +/-0.5 bin in 1/16-bin steps */
        float fc = f_best;
        m_best = -1.0f;
        for (int k = -8; k <= 8; k++) {
            float f = fc + (float)k * bin / 16.0f;
            float m = dft_mag(f);
            if (m > m_best) { m_best = m; f_best = f; }
        }
        /* periodic Hann: sum(w) = N/2  ->  peak amplitude = 2|Y| / (N/2) */
        amp_sum += 4.0f * m_best / (float)N;
        f_sum += f_best;
    }

    float amp_counts = amp_sum / (float)MEAS_AVG;
    o->ok = 1;
    o->raw_min = mn;
    o->raw_max = mx;
    o->clipped = (mn <= 8U || mx >= 4087U);
    o->freq_hz = f_sum / (float)MEAS_AVG;
    o->adc_mv = amp_counts * (ADC_VREF_V * 1000.0f / 4095.0f);
    o->v2_mv = o->adc_mv / OPAMP_GAIN;
}
