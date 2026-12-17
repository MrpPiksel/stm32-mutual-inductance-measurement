/*
 * EMF - Mutual inductance test rig, STM32F411RE (Nucleo-64), bare metal.
 *
 * Motor X     : T8 lead screw -> axial distance between coils d [mm]
 * Motor theta : on the carriage, rotates coil 2 -> alignment angle theta [deg]
 *
 * The simulation grid (sim_table.h, generated from simulation_results.csv) is
 * visited in order; at each point the motors stop, the drivers are disabled,
 * the simulated M value is printed to the serial port and the firmware waits
 * for a measurement to be taken.
 *
 * Serial terminal: 115200 8N1 (ST-LINK virtual COM port). Commands end with
 * Enter: home                 : home (X axis, and theta if it has a switch)
 *   sweep                : sweep the simulation grid
 *   next                 : (during a sweep) next point      [blue button B1
 * does the same] stop                 : stop / abort the sweep goto <d> <t> :
 * go to d [mm] and theta [deg]     e.g. goto 60 30 move <mm>            : move
 * X relative                  e.g. move -1.5 rotate <deg>         : rotate
 * theta relative            e.g. rotate 2 zero                 : set the
 * current angle as theta = 0 calibrate <d>        : enter the real d measured
 * with a ruler now (calibration) disable              : disable the motor
 * drivers (to turn by hand) status               : print current position and
 * status measure              : take one ADC measurement of V2 at the current
 * position test                 : op-amp self-test (coil 2 removed, D10 -> 100k
 * -> MCP6022 pin 3) help                 : show command list (Single-letter
 * shortcuts h, s, n, x, g, j, z, c, o, p, m, t are also accepted.)
 *
 * With MEAS_ENABLE=1 the sweep is automatic: at each point V2 (coil 2 voltage,
 * amplified by the MCP6022) is read on PB0 (A3) and printed next to M_sim.
 * tools/logger.py saves these lines to a file.
 */
#include "adc_meas.h"
#include "config.h"
#include "regs.h"
#include "sim_table.h"
#include "stepper.h"
#include "system.h"
#include "uart.h"

/* ------------------------------------------------------------------ */
/* Pin connections (Nucleo-F411RE Arduino header)                      */
/* ------------------------------------------------------------------ */
/*  X  STEP  PA0  (A0)  TIM2_CH1, AF1
 *  X  DIR   PA1  (A1)
 *  X  EN    PA4  (A2)
 *  X  HOME  PA8  (D7)  (if X_USE_HOME_SWITCH=1) switch -> GND, internal pull-up
 *  T  STEP  PB4  (D5)  TIM3_CH1, AF2   (T = theta axis)
 *  T  DIR   PB5  (D4)
 *  T  EN    PB10 (D6)
 *  T  HOME  PA9  (D8)  (if T_USE_HOME_SWITCH=1)
 *  LED      PA5  (LD2) when lit: ready to measure
 *  BUTTON   PC13 (B1)
 *  UART     PA2/PA3 (ST-LINK VCP)
 *  ADC      PB0  (A3)  ADC1_IN8: MCP6022 output (V2, biased at 1.65 V)
 *  TEST     PB6  (D10) TIM4_CH1, AF2: self-test square wave (high-Z when idle)
 */

#define X_STEPS_PER_MM                                                         \
  ((float)(MOTOR_FULL_STEPS_PER_REV * X_MICROSTEP) / X_LEAD_MM)
#define T_STEPS_PER_DEG                                                        \
  ((float)(MOTOR_FULL_STEPS_PER_REV * T_MICROSTEP) * T_GEAR_RATIO / 360.0f)

static stepper_t mx = {
    .tim = TIM2,
    .max_period_us = 0xFFFFFFFFU,
    .dir_port = GPIOA,
    .dir_pin = 1,
    .en_port = GPIOA,
    .en_pin = 4,
    .home_port = GPIOA,
    .home_pin = 8,
    .has_home = X_USE_HOME_SWITCH,
    .dir_invert = X_DIR_INVERT,
};

static stepper_t mt = {
    .tim = TIM3,
    .max_period_us = 0xFFFFU,
    .dir_port = GPIOB,
    .dir_pin = 5,
    .en_port = GPIOB,
    .en_pin = 10,
    .home_port = GPIOA,
    .home_pin = 9,
    .has_home = T_USE_HOME_SWITCH,
    .dir_invert = T_DIR_INVERT,
};

void TIM2_IRQHandler(void) { stepper_isr(&mx); }
void TIM3_IRQHandler(void) { stepper_isr(&mt); }

static int g_homed;
static float g_d_at_home_mm =
    D_AT_HOME_MM; /* can be updated with the 'calibrate' command */

/* ------------------------------------------------------------------ */
/* Unit conversions                                                    */
/* ------------------------------------------------------------------ */
static int32_t round_i(float v) {
  return (int32_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

static float x_mm_now(void) { return (float)mx.pos / X_STEPS_PER_MM; }
static float theta_now(void) { return (float)mt.pos / T_STEPS_PER_DEG; }
static float d_from_x(float x) { return g_d_at_home_mm + (float)D_SIGN * x; }
static float x_from_d(float d) { return (d - g_d_at_home_mm) * (float)D_SIGN; }

/* ------------------------------------------------------------------ */
/* Input: line reader + button                                         */
/* ------------------------------------------------------------------ */
enum { EV_NONE, EV_LINE, EV_NEXT, EV_ABORT };

static char line[64];
static uint32_t line_len;

static char to_lower(char c) {
  return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

/* Matches a whole command word (case-insensitive) and advances *pp past it */
static int match_word(const char **pp, const char *word) {
  const char *p = *pp;
  while (*p == ' ')
    p++;
  while (*word) {
    if (to_lower(*p) != *word)
      return 0;
    p++;
    word++;
  }
  if (*p != '\0' && *p != ' ')
    return 0;
  *pp = p;
  return 1;
}

static int at_end(const char *p) {
  while (*p == ' ')
    p++;
  return *p == '\0';
}

static int is_abort_cmd(const char *s) {
  const char *p = s;
  return (match_word(&p, "stop") || match_word(&p, "abort") ||
          match_word(&p, "x")) &&
         at_end(p);
}

static int is_next_cmd(const char *s) {
  const char *p = s;
  return (match_word(&p, "next") || match_word(&p, "n")) && at_end(p);
}

static int button_pressed_edge(void) {
  static int last = 1;
  static uint32_t t_last;
  int now = gpio_read(GPIOC, 13); /* B1 is active-low */
  int ev = 0;
  if (now != last && (millis() - t_last) > 30U) {
    t_last = millis();
    if (!now)
      ev = 1;
    last = now;
  }
  return ev;
}

static int poll_event(void) {
  if (button_pressed_edge())
    return EV_NEXT;

  int c;
  while ((c = uart_getc()) >= 0) {
    if (c == '\r' || c == '\n') {
      if (line_len == 0)
        continue;
      line[line_len] = '\0';
      line_len = 0;
      uart_puts("\n");
      if (is_abort_cmd(line))
        return EV_ABORT;
      if (is_next_cmd(line))
        return EV_NEXT;
      return EV_LINE;
    } else if ((c == 8 || c == 127) && line_len > 0) {
      line_len--;
      uart_puts("\b \b");
    } else if (c >= ' ' && line_len < sizeof(line) - 1U) {
      line[line_len++] = (char)c;
      uart_putc((char)c);
    }
  }
  return EV_NONE;
}

/* Parses a number like "  -12.5"; returns 1 on success and advances *pp */
static int parse_float(const char **pp, float *out) {
  const char *p = *pp;
  while (*p == ' ')
    p++;
  int neg = 0;
  if (*p == '-' || *p == '+')
    neg = (*p++ == '-');
  if ((*p < '0' || *p > '9') && *p != '.')
    return 0;
  float v = 0.0f, scale = 0.0f;
  for (; (*p >= '0' && *p <= '9') || *p == '.'; p++) {
    if (*p == '.') {
      if (scale != 0.0f)
        break;
      scale = 1.0f;
      continue;
    }
    v = v * 10.0f + (float)(*p - '0');
    if (scale != 0.0f)
      scale *= 10.0f;
  }
  if (scale != 0.0f)
    v /= scale;
  *out = neg ? -v : v;
  *pp = p;
  return 1;
}

/* ------------------------------------------------------------------ */
/* Motion                                                              */
/* ------------------------------------------------------------------ */
static void set_normal_profiles(void) {
  stepper_set_profile(&mx, X_START_SPEED_MM_S * X_STEPS_PER_MM,
                      X_MAX_SPEED_MM_S * X_STEPS_PER_MM,
                      X_ACCEL_MM_S2 * X_STEPS_PER_MM);
  stepper_set_profile(&mt, T_START_SPEED_DEG_S * T_STEPS_PER_DEG,
                      T_MAX_SPEED_DEG_S * T_STEPS_PER_DEG,
                      T_ACCEL_DEG_S2 * T_STEPS_PER_DEG);
}

/* Wait until the motors stop. On 'x', decelerate to a stop and return -1. */
static int wait_motion(void) {
  int aborted = 0;
  while (mx.busy || mt.busy) {
    if (!aborted && poll_event() == EV_ABORT) {
      stepper_stop(&mx);
      stepper_stop(&mt);
      aborted = 1;
    }
  }
  if (aborted) {
    uart_puts("Stopped.\n");
    return -1;
  }
  return 0;
}

/* Drives one axis to its home switch; switch point + backoff = position 0 */
__attribute__((unused)) static int home_axis(stepper_t *m, const char *name,
                                             float steps_per_unit, float v_home,
                                             float backoff, float max_travel) {
  int32_t backoff_steps = round_i(backoff * steps_per_unit);
  int32_t max_steps = round_i(max_travel * steps_per_unit);
  float v = v_home * steps_per_unit;

  uart_puts("Home: ");
  uart_puts(name);
  uart_puts("...\n");

  /* constant-speed fast approach */
  stepper_set_profile(m, v, v, 1.0f);
  if (stepper_home_pressed(m)) { /* if already on the switch, move off first */
    stepper_move_rel(m, 2 * backoff_steps);
    if (wait_motion())
      return -1;
  }
  stepper_move_rel(m, -max_steps);
  if (wait_motion())
    return -1;
  if (!m->hit_home) {
    uart_puts(
        "ERROR: home switch not found (wiring / switch / X_DIR_INVERT?)\n");
    return -1;
  }

  /* back off, then a slow, repeatable second approach */
  stepper_move_rel(m, backoff_steps);
  if (wait_motion())
    return -1;
  stepper_set_profile(m, v * 0.25f, v * 0.25f, 1.0f);
  stepper_move_rel(m, -2 * backoff_steps);
  if (wait_motion())
    return -1;
  if (!m->hit_home) {
    uart_puts("ERROR: switch not detected on second approach\n");
    return -1;
  }

  stepper_set_profile(m, v, v, 1.0f);
  stepper_move_rel(m, backoff_steps);
  if (wait_motion())
    return -1;
  m->pos = 0;
  return 0;
}

static int do_home(void) {
  g_homed = 0;
#if X_USE_HOME_SWITCH
  int r = home_axis(&mx, "X", X_STEPS_PER_MM, X_HOMING_SPEED_MM_S,
                    X_HOMING_BACKOFF_MM, X_TRAVEL_MM + 10.0f);
#else
  /* no switch: the carriage's current position is X = 0 */
  int r = 0;
  mx.pos = 0;
  uart_puts("No X switch: current position taken as X = 0.\n");
#endif
#if T_USE_HOME_SWITCH
  if (r == 0) {
    r = home_axis(&mt, "theta", T_STEPS_PER_DEG, T_HOMING_SPEED_DEG_S,
                  T_HOMING_BACKOFF_DEG, 400.0f);
    if (r == 0) {
      /* position 0 = switch + backoff; theta=0 is T_HOME_OFFSET_DEG away from
       * here */
      mt.pos = -round_i(T_HOME_OFFSET_DEG * T_STEPS_PER_DEG);
    }
  }
#endif
  set_normal_profiles();
  if (r == 0) {
    g_homed = 1;
    uart_puts("Home done. d = ");
    uart_put_fixed(d_from_x(0.0f), 1);
    uart_puts(" mm (check with a ruler; if different, correct with 'calibrate "
              "<d>')\n");
  }
  return r;
}

/* Drive both motors simultaneously to d [mm], theta [deg] */
static int move_to(float d_mm, float theta_deg) {
  float x = x_from_d(d_mm);
  if (x < 0.0f || x > X_TRAVEL_MM) {
    uart_puts("ERROR: d = ");
    uart_put_fixed(d_mm, 1);
    uart_puts(" mm unreachable (outside X range)\n");
    return -1;
  }
  if (theta_deg < T_MIN_DEG || theta_deg > T_MAX_DEG) {
    uart_puts("ERROR: angle out of limits\n");
    return -1;
  }
  stepper_move_abs(&mx, round_i(x * X_STEPS_PER_MM));
  stepper_move_abs(&mt, round_i(theta_deg * T_STEPS_PER_DEG));
  return wait_motion();
}

static void print_status(void) {
  uart_puts("d = ");
  uart_put_fixed(d_from_x(x_mm_now()), 2);
  uart_puts(" mm  (X = ");
  uart_put_fixed(x_mm_now(), 2);
  uart_puts(" mm)   theta = ");
  uart_put_fixed(theta_now(), 2);
  uart_puts(" deg   home: ");
  uart_puts(g_homed ? "yes" : "no");
#if X_USE_HOME_SWITCH
  uart_puts("   X switch: ");
  uart_puts(stepper_home_pressed(&mx) ? "PRESSED" : "open");
#endif
  uart_puts("\n");
}

static void led(int on) { gpio_write(GPIOA, 5, on); }

/* ------------------------------------------------------------------ */
/* ADC measurement                                                     */
/* ------------------------------------------------------------------ */
#define MEAS_LOCK_MIN_MV 20.0f /* lock the frequency only on a clear signal */
static float g_f_lock;         /* 0 = not locked: full search */

/* Prints ",f_Hz,V2_mV,M_meas_nH,clip" for one measurement */
static void print_meas_fields(const meas_t *m) {
  if (!m->ok) {
    uart_puts(",ERR,ERR,ERR,ERR");
    return;
  }
  uart_puts(",");
  uart_put_fixed(m->freq_hz, 1);
  uart_puts(",");
  uart_put_fixed(m->v2_mv, 4);
  uart_puts(",");
  if (SIG_I1_MA_PEAK > 0.0f) {
    /* M = V2 / (w I1), per turn pair -> comparable with M_sim (N1 = N2 = 1) */
    float m_nh = m->v2_mv / (2.0f * 3.14159265f * m->freq_hz * SIG_I1_MA_PEAK) *
                 1e9f / (float)(COIL_N1 * COIL_N2);
    uart_put_fixed(m_nh, 4);
  } else {
    uart_puts("NA");
  }
  uart_puts(m->clipped ? ",1" : ",0");
}

static void measure(meas_t *m) {
  adc_meas_run(m, g_f_lock);
  if (g_f_lock == 0.0f && m->ok && !m->clipped && m->adc_mv > MEAS_LOCK_MIN_MV)
    g_f_lock = m->freq_hz;
}

static void cmd_measure(void) {
  meas_t m;
  g_f_lock = 0.0f; /* manual measurement: always a full search */
  led(1);
  adc_meas_run(&m, 0.0f);
  led(0);
  if (!m.ok) {
    uart_puts("ERROR: ADC timeout\n");
    return;
  }
  uart_puts("f = ");
  uart_put_fixed(m.freq_hz, 1);
  uart_puts(" Hz   ADC = ");
  uart_put_fixed(m.adc_mv, 2);
  uart_puts(" mV peak   V2 = ");
  uart_put_fixed(m.v2_mv, 4);
  uart_puts(" mV peak   raw ");
  uart_put_int(m.raw_min);
  uart_puts("..");
  uart_put_int(m.raw_max);
  uart_puts(m.clipped
                ? "   CLIPPING! lower the generator amplitude or the gain\n"
                : "\n");
}

/* ------------------------------------------------------------------ */
/* Op-amp self-test                                                    */
/* ------------------------------------------------------------------ */
/* Square wave on PB6 at SIG_FREQ_HZ, high for 1/div of the period.
 * div = 0: output off, pin high-Z. */
static void test_signal(uint32_t div) {
  TIM4->CR1 = 0;
  if (div == 0U) {
    gpio_mode(GPIOB, 6, GPIO_MODE_AN);
    return;
  }
  uint32_t period = (uint32_t)((float)TIMCLK_HZ / SIG_FREQ_HZ + 0.5f);
  uint32_t psc = period / 65536U; /* TIM4 is 16-bit */
  period /= psc + 1U;
  TIM4->PSC = psc;
  TIM4->ARR = period - 1U;
  TIM4->CCR1 = period - period / div; /* PWM mode 2: high while CNT >= CCR1 */
  TIM4->CCMR1 = TIM_CCMR1_OC1M_PWM2 | TIM_CCMR1_OC1PE;
  TIM4->CCER = TIM_CCER_CC1E;
  TIM4->CNT = 0;
  TIM4->EGR = TIM_EGR_UG;
  gpio_af(GPIOB, 6, 2); /* PB6 = TIM4_CH1 */
  TIM4->CR1 = TIM_CR1_CEN;
}

static int test_check(const char *name, float v, int dec, const char *unit,
                      float lo, float hi) {
  int ok = (v >= lo && v <= hi);
  uart_puts(ok ? "  [OK]   " : "  [FAIL] ");
  uart_puts(name);
  uart_put_fixed(v, dec);
  uart_puts(unit);
  uart_puts("   (expected ");
  uart_put_fixed(lo, dec);
  uart_puts(" .. ");
  uart_put_fixed(hi, dec);
  uart_puts(")\n");
  return ok;
}

static void cmd_opamp_test(void) {
  static const uint32_t div[3] = {0U, 2U, 6U}; /* off, full, half amplitude */
  meas_t m[3];

  uart_puts("Op-amp test: coil 2 removed, D10 -> 100k -> MCP6022 pin 3\n");
  for (int i = 0; i < 3; i++) {
    test_signal(div[i]);
    delay_ms(500); /* let the 10 uF capacitor settle */
    adc_meas_run(&m[i], 0.0f);
  }
  test_signal(0);
  if (!m[0].ok || !m[1].ok || !m[2].ok) {
    uart_puts("ERROR: ADC timeout\n");
    return;
  }

  /* fundamental of a square wave with duty D: (2 V / pi) sin(pi D)
   * -> D = 1/2: 2V/pi,  D = 1/6: exactly half of that */
  float vin = 2.0f * ADC_VREF_V * 1000.0f / 3.14159265f * TEST_R_SHUNT_OHM /
              (TEST_R_SERIES_OHM + TEST_R_SHUNT_OHM);
  float wrc = 2.0f * 3.14159265f * SIG_FREQ_HZ * AA_R_OHM * AA_C_F;
  float gain = m[1].adc_mv * __builtin_sqrtf(1.0f + wrc * wrc) / vin;
  float dc = 0.5f * (float)(m[0].raw_min + m[0].raw_max) * ADC_VREF_V / 4095.0f;
  float ratio = m[1].adc_mv > 0.0f ? m[2].adc_mv / m[1].adc_mv : 0.0f;

  int ok = 1;
  ok &= test_check("DC bias       = ", dc, 2, " V", 0.45f * ADC_VREF_V,
                   0.55f * ADC_VREF_V);
  ok &= test_check("signal off    = ", m[0].adc_mv, 2, " mV", 0.0f, 10.0f);
  ok &= test_check("gain          = ", gain, 2, "",
                   OPAMP_GAIN * (1.0f - TEST_GAIN_TOL),
                   OPAMP_GAIN * (1.0f + TEST_GAIN_TOL));
  ok &= test_check("half / full   = ", ratio, 3, "", 0.47f, 0.53f);
  if (m[1].clipped || m[2].clipped) {
    uart_puts("  [FAIL] ADC clipping\n");
    ok = 0;
  }
  uart_puts("  input (calculated) = ");
  uart_put_fixed(vin, 2);
  uart_puts(" mV peak, ADC = ");
  uart_put_fixed(m[1].adc_mv, 2);
  uart_puts(" mV peak\n");

  if (ok)
    uart_puts("RESULT: PASS\n");
  else if (gain < 0.3f)
    uart_puts("RESULT: FAIL - no signal (D10 / 100k / A3 wiring, supply, coil "
              "2 still connected?)\n");
  else if (gain > 0.7f && gain < 1.5f)
    uart_puts("RESULT: FAIL - gain is about 1 (Rg / Cg branch open?)\n");
  else
    uart_puts("RESULT: FAIL - see the lines above\n");
}

/* ------------------------------------------------------------------ */
/* Simulation grid sweep                                               */
/* ------------------------------------------------------------------ */
static void run_sweep(void) {
  int total = SIM_N_D * SIM_N_THETA, k = 0;

#if X_USE_HOME_SWITCH
  if (!g_homed && do_home() != 0)
    return;
#else
  if (!g_homed) {
    uart_puts("First bring the carriage to the start end with 'move <mm>', "
              "then type 'home'.\n");
    return;
  }
#endif

  uart_puts("\n=== SWEEP: ");
  uart_put_int(total);
#if MEAS_ENABLE
  uart_puts(" points, automatic ADC measurement. Abort: 'stop' ===\n");
#else
  uart_puts(" points. Take a measurement at each point; next: B1 button or "
            "'next', abort: 'stop' ===\n");
#endif
#if MEAS_ENABLE
  uart_puts("CSV,point,d_mm,theta_deg,M_sim_nH,f_Hz,V2_mV,M_meas_nH,clip\n");
  g_f_lock = 0.0f;
#else
  uart_puts("CSV,point,d_mm,theta_deg,M_sim_nH\n");
#endif

  for (int i = 0; i < SIM_N_D; i++) {
    for (int jj = 0; jj < SIM_N_THETA; jj++) {
      /* serpentine order: theta alternates direction per d -> no wasted
       * rotation */
      int j = (i & 1) ? (SIM_N_THETA - 1 - jj) : jj;
      k++;

      if (move_to(SIM_D_MM[i], SIM_THETA_DEG[j]) != 0)
        goto out;

#if DISABLE_DRIVERS_WHILE_MEASURING
      stepper_enable(&mx, 0);
      stepper_enable(&mt, 0);
#endif
      delay_ms(SETTLE_MS);
      led(1);

      uart_puts("CSV,");
      uart_put_int(k);
      uart_puts(",");
      uart_put_fixed(d_from_x(x_mm_now()), 2);
      uart_puts(",");
      uart_put_fixed(theta_now(), 2);
      uart_puts(",");
      uart_put_fixed(SIM_M_NH[i][j], 4);

#if MEAS_ENABLE
      meas_t m;
      measure(&m);
      print_meas_fields(&m);
      uart_puts("\n");
      if (m.ok && m.clipped)
        uart_puts("WARNING: ADC clipping at this point\n");
      /* automatic: only check for an abort, then continue */
      int ev;
      while ((ev = poll_event()) != EV_NONE) {
        if (ev == EV_ABORT) {
          led(0);
          uart_puts("Aborted.\n");
          goto out;
        }
      }
#elif AUTO_DWELL_MS > 0
      uart_puts("\n");
      uint32_t t0 = millis();
      while ((millis() - t0) < AUTO_DWELL_MS) {
        int ev = poll_event();
        if (ev == EV_ABORT) {
          led(0);
          uart_puts("Aborted.\n");
          goto out;
        }
        if (ev == EV_NEXT)
          break;
      }
#else
      uart_puts("\n");
      for (;;) {
        int ev = poll_event();
        if (ev == EV_NEXT)
          break;
        if (ev == EV_ABORT) {
          led(0);
          uart_puts("Aborted.\n");
          goto out;
        }
        if (ev == EV_LINE)
          uart_puts("Sweep in progress: 'next' = next point, 'stop' = abort\n");
      }
#endif
      led(0);
    }
  }
  uart_puts("=== SWEEP DONE ===\n");
  move_to(SIM_D_MM[0], 0.0f);
out:
  return;
}

/* ------------------------------------------------------------------ */
/* Commands                                                            */
/* ------------------------------------------------------------------ */
static void print_help(void) {
  uart_puts(
      "\nEMF mutual inductance rig - STM32F411RE\n"
#if X_USE_HOME_SWITCH
      "  home                 home the axes\n"
#else
      "  home                 take the carriage's current position as X=0 "
      "(start)\n"
#endif
      "  sweep                sweep the simulation grid (B1 button also starts "
      "it)\n"
      "  stop                 stop motors or abort the sweep\n"
      "  next                 (during manual sweep) advance to the next point\n"
      "  goto <mm> <deg>      go to d[mm] and theta[deg]           e.g. goto "
      "60 30\n"
      "  move <mm>            move X relative                      e.g. move "
      "-1.5\n"
      "  rotate <deg>         rotate theta relative                e.g. rotate "
      "2\n"
      "  zero                 set current angle as theta=0\n"
      "  calibrate <mm>       enter the real current d[mm]         e.g. "
      "calibrate 22.5\n"
      "  measure              measure V2 once with the ADC (check gain / "
      "clipping)\n"
      "  test                 op-amp self-test (coil 2 removed, D10 -> 100k -> "
      "pin 3)\n"
      "  disable              disable motor drivers (to turn by hand)\n"
      "  status               show current position and status\n"
      "  help                 show this command list\n");
}

static void jog_x(float mm) {
  float x = x_mm_now() + mm;
  if (g_homed && (x < 0.0f || x > X_TRAVEL_MM)) {
    uart_puts("ERROR: X out of limits\n");
    return;
  }
  stepper_move_rel(&mx, round_i(mm * X_STEPS_PER_MM));
  wait_motion();
  print_status();
}

static void jog_theta(float deg) {
  float t = theta_now() + deg;
  if (t < T_MIN_DEG || t > T_MAX_DEG) {
    uart_puts("ERROR: angle out of limits (use 'zero' to reset current angle "
              "to 0)\n");
    return;
  }
  stepper_move_rel(&mt, round_i(deg * T_STEPS_PER_DEG));
  wait_motion();
  print_status();
}

static void handle_line(const char *s) {
  const char *p = s;
  float a, b;

  if (match_word(&p, "home") || match_word(&p, "h")) {
    if (at_end(p))
      do_home();
    else
      print_help();
  } else if (match_word(&p, "sweep") || match_word(&p, "s")) {
    if (at_end(p))
      run_sweep();
    else
      print_help();
  } else if (match_word(&p, "goto") || match_word(&p, "go") ||
             match_word(&p, "g")) {
    if (!g_homed) {
      uart_puts("Home first with 'home'.\n");
      return;
    }
    if (parse_float(&p, &a) && parse_float(&p, &b) && at_end(p))
      move_to(a, b);
    else
      uart_puts("Usage: goto <d_mm> <theta_deg>   (e.g. goto 60 30)\n");
    print_status();
  } else if (match_word(&p, "move")) {
    match_word(&p, "x");
    if (parse_float(&p, &a) && at_end(p))
      jog_x(a);
    else
      uart_puts("Usage: move <mm>   (e.g. move -1.5)\n");
  } else if (match_word(&p, "rotate") || match_word(&p, "angle")) {
    match_word(&p, "theta");
    match_word(&p, "t");
    if (parse_float(&p, &a) && at_end(p))
      jog_theta(a);
    else
      uart_puts("Usage: rotate <deg>   (e.g. rotate 2)\n");
  } else if (match_word(&p, "jog") || match_word(&p, "j")) {
    if ((match_word(&p, "x") || match_word(&p, "d")) && parse_float(&p, &a) &&
        at_end(p))
      jog_x(a);
    else if ((match_word(&p, "theta") || match_word(&p, "t")) &&
             parse_float(&p, &a) && at_end(p))
      jog_theta(a);
    else
      uart_puts("Usage: move <mm>  |  rotate <deg>\n");
  } else if (match_word(&p, "zero") || match_word(&p, "z")) {
    if (at_end(p)) {
      mt.pos = 0;
      uart_puts("theta set to 0.\n");
    } else {
      print_help();
    }
  } else if (match_word(&p, "calibrate") || match_word(&p, "c")) {
    if (parse_float(&p, &a) && at_end(p)) {
      /* d = d_home + sign * x  ->  d_home = d - sign * x */
      g_d_at_home_mm = a - (float)D_SIGN * x_mm_now();
      uart_puts("Calibration: d at home = ");
      uart_put_fixed(g_d_at_home_mm, 2);
      uart_puts(" mm (to make it permanent, set D_AT_HOME_MM in config.h)\n");
    } else {
      uart_puts("Usage: calibrate <measured_d_mm>   (e.g. calibrate 22.5)\n");
    }
  } else if (match_word(&p, "measure") || match_word(&p, "m")) {
    if (at_end(p)) {
      stepper_enable(&mx, 0);
      stepper_enable(&mt, 0);
      cmd_measure();
    } else {
      print_help();
    }
  } else if (match_word(&p, "test") || match_word(&p, "t")) {
    if (at_end(p)) {
      stepper_enable(&mx, 0);
      stepper_enable(&mt, 0);
      cmd_opamp_test();
    } else {
      print_help();
    }
  } else if (match_word(&p, "disable") || match_word(&p, "off") ||
             match_word(&p, "o")) {
    if (at_end(p)) {
      stepper_enable(&mx, 0);
      stepper_enable(&mt, 0);
      uart_puts("Drivers disabled.\n");
    } else {
      print_help();
    }
  } else if (match_word(&p, "status") || match_word(&p, "p")) {
    if (at_end(p))
      print_status();
    else
      print_help();
  } else {
    print_help();
  }
}

/* ------------------------------------------------------------------ */
int main(void) {
  clock_init();

  RCC->AHB1ENR |=
      RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
  RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
  (void)RCC->APB1ENR; /* short delay after enabling the clocks */

  uart_init();

  gpio_mode(GPIOA, 5, GPIO_MODE_OUT); /* LD2 */
  gpio_mode(GPIOC, 13, GPIO_MODE_IN); /* B1 (external pull-up on the board) */

  gpio_af(GPIOA, 0, 1); /* PA0 = TIM2_CH1 -> X STEP */
  gpio_af(GPIOB, 4, 2); /* PB4 = TIM3_CH1 -> theta STEP */

  stepper_init(&mx);
  stepper_init(&mt);
  set_normal_profiles();

  nvic_enable_irq(TIM2_IRQn);
  nvic_enable_irq(TIM3_IRQn);

  adc_meas_init();
  test_signal(0); /* PB6 high-Z until 'test' */

  print_help();
#if !X_USE_HOME_SWITCH
  uart_puts("Note: no X home switch -> bring the carriage to the start end "
            "with 'move <mm>', then type 'home'.\n");
#endif
#if !T_USE_HOME_SWITCH
  uart_puts("Note: no theta home switch -> coils assumed coaxial (theta=0) at "
            "power-up.\n");
#endif
  uart_puts("> ");

  for (;;) {
    int ev = poll_event();
    if (ev == EV_LINE) {
      handle_line(line);
      uart_puts("> ");
    } else if (ev == EV_NEXT) { /* button while idle = start sweep */
      run_sweep();
      uart_puts("> ");
    } else if (ev == EV_ABORT) {
      uart_puts("> ");
    }
  }
}
