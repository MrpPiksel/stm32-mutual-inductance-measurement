/*
 * Rig configuration. Check the mechanical values against YOUR own setup.
 *
 *  Motor X (linear axis): NEMA17 + T8 lead screw (300 mm) + brass nut.
 *      The nut pushes the carriage holding Motor theta -> coil-to-coil distance d.
 *  Motor theta (angle): mounted on the carriage, rotates coil 2 -> alignment angle theta.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ===================== Driver / motor ===================== */
#define MOTOR_FULL_STEPS_PER_REV   200     /* NEMA17: 1.8 deg/step */

/* Microstepping configured via driver MS1/MS2/MS3 pins (A4988/DRV8825/TMC2208) */
#define X_MICROSTEP                16
#define T_MICROSTEP                16

/* STEP pulse width [us]. A4988 >= 1 us, DRV8825 >= 1.9 us. */
#define STEP_PULSE_US              10

/* EN pin active-low (true for A4988/DRV8825/TMC2208) */
#define DRIVER_EN_ACTIVE_LOW       1

/* ===================== X axis (T8 lead screw) ===================== */
/* Most T8 lead screws: 2 mm pitch, 4 starts -> LEAD = 8 mm/rev.
 * If using a single-start screw, set this to 2.0f. (Turn the nut 1 rev and measure.) */
#define X_LEAD_MM                  8.0f
#define X_TRAVEL_MM                280.0f  /* 300 mm screw minus nut/bearing margin: software limit */
#define X_DIR_INVERT               0       /* Set to 1 if motion direction is reversed */
#define X_MAX_SPEED_MM_S           15.0f
#define X_ACCEL_MM_S2              40.0f
#define X_START_SPEED_MM_S         1.0f

/* Is there an X home switch?
 *  1: drives to switch on PA8 (NO microswitch, pin -> GND).
 *  0: no switch. Move the carriage to the minimum-d end with 'move <mm>' and
 *     type 'home': that position is taken as X = 0. The carriage travels in
 *     0..X_TRAVEL_MM, so ensure there is X_TRAVEL_MM of free screw travel from X = 0. */
#define X_USE_HOME_SWITCH          0
#define X_HOMING_SPEED_MM_S        5.0f
#define X_HOMING_BACKOFF_MM        2.0f

/* ---- d <-> X mapping ----
 * Measure the CENTER-to-CENTER distance between the two coils with a ruler at X home.
 * Set D_SIGN = +1 if d increases as the carriage moves away from home, -1 if it decreases. */
#define D_AT_HOME_MM               32.0f
#define D_SIGN                     (+1)

/* ===================== Theta axis ===================== */
#define T_GEAR_RATIO               1.0f    /* 1.0 for direct drive, or belt/gear reduction ratio */
#define T_DIR_INVERT               0
#define T_MAX_SPEED_DEG_S          90.0f
#define T_ACCEL_DEG_S2             180.0f
#define T_START_SPEED_DEG_S        5.0f
#define T_MIN_DEG                  (-90.0f) /* Software limit to prevent coil wire wrap */
#define T_MAX_DEG                  (180.0f)

/* Is there a home switch for theta? 0: coil is assumed manually aligned to theta=0 (coaxial) at power-up.
 * 1: drives to switch on PA9; T_HOME_OFFSET_DEG = angle from switch position to theta=0. */
#define T_USE_HOME_SWITCH          0
#define T_HOMING_SPEED_DEG_S       20.0f
#define T_HOMING_BACKOFF_DEG       3.0f
#define T_HOME_OFFSET_DEG          0.0f

/* ===================== Measurement / sweep ===================== */
/* Disable drivers during measurement: stepper chopper PWM can induce noise into the coil. */
#define DISABLE_DRIVERS_WHILE_MEASURING 1
/* Mechanical vibration settling delay after motion stops [ms] */
#define SETTLE_MS                  500
/* 0: wait for button / 'next' at each point (when MEAS_ENABLE=0). >0: dwell this many ms and continue. */
#define AUTO_DWELL_MS              0

#define UART_BAUD                  115200

/* ===================== ADC V2 measurement ===================== */
/* Coil 1 is driven by a signal generator (sine wave). The induced voltage V2 in Coil 2
 * is amplified by an MCP6022 and fed to PB0 (Nucleo A3, ADC1_IN8).
 * 1: automatic ADC measurement is taken at each grid point and the sweep advances automatically.
 * 0: manual mode (advance via B1 button or 'next'). */
#define MEAS_ENABLE                1

/* Signal generator frequency. Firmware searches within +/-SIG_FREQ_SEARCH around this value
 * for the true spectral peak (MCU internal HSI clock may have ~1% tolerance). */
#define SIG_FREQ_HZ                10000.0f
#define SIG_FREQ_SEARCH            0.05f    /* +/-5% */

/* Op-amp AC gain: 1 + Rf/Rg  (Rf = 4.7k, Rg = 1k -> 5.7) */
#define OPAMP_GAIN                 5.7f
#define ADC_VREF_V                 3.3f     /* VDDA = 3.3 V on Nucleo */

#define MEAS_N_SAMPLES             8192     /* samples per capture (~61 ms) */
#define MEAS_AVG                   4        /* number of averaged captures */

/* Coil turn counts: measured M is divided by N1*N2 for direct comparison with
 * single-turn simulation values. */
#define COIL_N1                    32
#define COIL_N2                    32

/* Peak current in Coil 1 [mA]. If known (e.g. measured across a 1 ohm series sense
 * resistor on an oscilloscope), enter it here so M is computed directly.
 * 0: unknown -> only V2 is reported; tools/logger.py fits the scale factor automatically. */
#define SIG_I1_MA_PEAK             0.0f

/* ===================== Op-amp self-test ('test' command) ===================== */
/* Coil 2 REMOVED.  D10 (PB6) -- TEST_R_SERIES -- pin 3 (INA+)
 * TEST_R_SHUNT: existing 10k bias resistor between pin 3 and VBIAS.
 * D10 outputs a 3.3 V square wave at SIG_FREQ_HZ; the divider attenuates it to ~+/-150 mV. */
#define TEST_R_SERIES_OHM          100000.0f
#define TEST_R_SHUNT_OHM           10000.0f
#define TEST_GAIN_TOL              0.15f    /* allowed gain tolerance (+/-15%) */
/* RC filter between op-amp output and PB0 (its attenuation is compensated in the self-test).
 * Circuit has only a 330 ohm series resistor and no capacitor -> C = 0. */
#define AA_R_OHM                   330.0f
#define AA_C_F                     0.0f

#endif /* CONFIG_H */
