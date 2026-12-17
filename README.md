# EMF Test Rig: STM32F411RE Bare-Metal Firmware

Traverses the `d x theta` grid of the simulation (`../simulation_results.csv`) on the physical test rig:

- **Motor X**: NEMA17 + T8 lead screw (300 mm) + brass nut. The nut drives the carriage holding the theta motor to vary the axial distance **d** between the coils.
- **Motor theta**: Mounted on the carriage; rotates Coil 2 to set the alignment angle **theta**.

No HAL or CMSIS is used. Register definitions live in `src/regs.h` and startup code in `src/startup.c`.

## Pinout (Nucleo-F411RE)

| Signal | Pin | Nucleo Header | Note |
|---|---|---|---|
| X STEP | PA0 | A0 | TIM2_CH1 (hardware pulse generation) |
| X DIR | PA1 | A1 | |
| X EN | PA4 | A2 | active-low |
| X HOME switch | PA8 | D7 | NO switch -> GND (internal pull-up) |
| theta STEP | PB4 | D5 | TIM3_CH1 |
| theta DIR | PB5 | D4 | |
| theta EN | PB10 | D6 | active-low |
| theta HOME switch (optional) | PA9 | D8 | `T_USE_HOME_SWITCH 1` |
| LED | PA5 | LD2 | lit when ready to measure |
| Button | PC13 | B1 | start sweep / next point |
| UART | PA2/PA3 | USB (ST-LINK VCP) | 115200 8N1 |
| ADC (V2) | PB0 | A3 | ADC1_IN8, MCP6022 output (biased at 1.65 V) |
| Self-test | PB6 | D10 | TIM4_CH1, square wave for `test` (high-Z when idle) |

Stepper drivers (A4988 / DRV8825 / TMC2208): wire STEP, DIR, and EN as above. Connect board GND to driver GND. Driver logic supply (VDD) must be 3.3 V.
On A4988, **bridge RESET and SLEEP together**. Set microstepping via MS1..MS3 jumpers (default 1/16) and adjust current limit (Vref) for your motors.

## Configuration: `src/config.h`

Check these parameters before first run:

1. **`X_LEAD_MM`**: Most T8 lead screws have an 8 mm lead (2 mm pitch, 4 starts). Turn the nut one full revolution and measure linear travel.
2. **`X_MICROSTEP`, `T_MICROSTEP`**: MS jumper setting on the stepper drivers.
3. **`D_AT_HOME_MM`, `D_SIGN`**: Center-to-center distance between the two coils at home, and whether `d` increases (`+1`) or decreases (`-1`) away from home. Can also be calibrated at runtime with `calibrate <d>`.
4. **`X_DIR_INVERT`, `T_DIR_INVERT`**: Set to `1` if a motor runs in reverse.

## Build and Flash

```bash
cd firmware
make            # build/emf_rig.elf, build/emf_rig.bin
make flash      # OpenOCD + ST-LINK
```

Alternatively, drag and drop `build/emf_rig.bin` onto the Nucleo USB mass-storage drive (`NODE_F411RE`).

If the simulation grid changes (`linspace` values in `mutual_inductance.py`):

```bash
python mutual_inductance.py     # regenerate CSV
cd firmware && make table && make
```

## Serial Commands

Open a serial terminal (`screen /dev/ttyACM0 115200` or PuTTY):

```
home                 home X axis (or set current position as X = 0 if no switch)
sweep                sweep the simulation grid (B1 button also starts it)
next / B1            advance to next point (when MEAS_ENABLE = 0)
stop                 stop motors / abort sweep
goto 60 30           move to d = 60 mm, theta = 30 deg
move -1.5            move X relative (mm)
rotate 2             rotate theta relative (deg)
zero                 set current angle as theta = 0
calibrate 45.2       enter real d [mm] measured with a ruler
measure              measure V2 once with the ADC (check gain / clipping)
test                 op-amp self-test (see below)
disable              disable motor drivers
status               show current position and status
help                 show command list
```

First-time setup:

1. Run `home`, then measure the center-to-center coil distance with a ruler and enter `calibrate <d>`.
2. If there is no theta home switch, align the coils coaxially with `rotate <deg>` and run `zero`.
3. Start the grid sweep with `sweep`.

At each grid point the motors stop, drivers are disabled (to prevent chopper noise coupling into Coil 2), `SETTLE_MS` elapses, and LD2 turns on. With `MEAS_ENABLE 1` (default), ADC measurements run automatically and print CSV lines:

```
CSV,point,d_mm,theta_deg,M_sim_nH,f_Hz,V2_mV,M_meas_nH,clip
```

## ADC V2 Measurement (`MEAS_ENABLE 1`)

Coil 1 is driven by a sine-wave signal generator (default 10 kHz). The induced voltage `V2 = w * M * I1` in Coil 2 is amplified by an MCP6022 and sampled on PB0 (A3).

### Circuit (MCP6022, single 3.3 V supply)

```
 VBIAS (1.65 V) : 3V3 -- 10k --+-- 10k -- GND,   VBIAS -- 100nF -- GND
 Pin 3 (INA+)   : VBIAS -- 10k -- pin 3;  pin 3 -- 10uF -- Coil 2 -- GND   (10uF + lead at pin 3)
 Pin 2 (INA-)   : 4.7k -- pin 1;  1k -- 10uF -- GND      AC gain = 1 + 4.7k/1k = 5.7, DC gain = 1
 Pin 1 (OUTA)   : 330 ohm -- PB0 (A3);  BAT85 clamp diodes from PB0 to 3V3 and GND
 Pin 7 <-> 6, pin 5 -- VBIAS (unused channel)
 Pin 8 = 3V3, pin 4 = GND, 100nF decoupling capacitor across supply pins
```

- Twist Coil 2 leads and place the amplifier close to the coil.
- Run `goto 32 30` and `measure` first, then adjust generator amplitude so peak ADC voltage is ~1.2-1.4 V without `CLIPPING!`.

### Op-Amp Self-Test (`test` command)

No signal generator required. Disconnect Coil 2 and wire:

```
D10 (PB6) -- 100k -- MCP6022 pin 3
```

Typing `test` drives a square wave at `SIG_FREQ_HZ` on D10 and checks DC bias, noise floor, gain, and half-amplitude linearity, printing `PASS` or `FAIL`. D10 returns to high-Z afterward.

### Logging to Disk

```bash
pip install pyserial matplotlib
# home / calibrate in a serial terminal first, close the terminal, then:
python tools/logger.py /dev/ttyACM0 --plot
```

Saves raw data and simulation comparison CSVs (plus plot) under `measurements/`.
