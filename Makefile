# STM32F411RE bare-metal build (arm-none-eabi-gcc)
#   make          -> build/emf_rig.elf / .bin
#   make flash    -> flash via OpenOCD + ST-LINK
#   make table    -> generate src/sim_table.h from simulation_results.csv
#   make test-flash -> build and flash the stepper motor test program

TARGET  = emf_rig
BUILD   = build
SRCS    = src/startup.c src/system.c src/uart.c src/stepper.c src/adc_meas.c src/main.c

CC      = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
SIZE    = arm-none-eabi-size

CPU     = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS  = $(CPU) -O2 -g3 -std=c11 -Wall -Wextra -ffreestanding -fno-math-errno \
          -ffunction-sections -fdata-sections -fsingle-precision-constant
LDFLAGS = $(CPU) -T stm32f411re.ld -nostdlib -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map
LDLIBS  = -lgcc

OBJS    = $(SRCS:src/%.c=$(BUILD)/%.o)

TEST_SRCS = src/startup.c src/system.c src/uart.c src/stepper.c src/motor_test.c
TEST_OBJS = $(TEST_SRCS:src/%.c=$(BUILD)/%.o)

all: $(BUILD)/$(TARGET).bin
	$(SIZE) $(BUILD)/$(TARGET).elf

$(BUILD)/%.o: src/%.c src/*.h | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS) stm32f411re.ld
	$(CC) $(LDFLAGS) $(OBJS) $(LDLIBS) -o $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD):
	mkdir -p $@

flash: $(BUILD)/$(TARGET).elf
	openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
	        -c "program $< verify reset exit"

test: $(BUILD)/motor_test.bin
	$(SIZE) $(BUILD)/motor_test.elf

$(BUILD)/motor_test.elf: $(TEST_OBJS) stm32f411re.ld
	$(CC) $(LDFLAGS:$(TARGET).map=motor_test.map) $(TEST_OBJS) $(LDLIBS) -o $@

$(BUILD)/motor_test.bin: $(BUILD)/motor_test.elf
	$(OBJCOPY) -O binary $< $@

test-flash: $(BUILD)/motor_test.elf
	openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
	        -c "program $< verify reset exit"

PIN_SRCS = src/startup.c src/system.c src/uart.c src/pin_test.c
PIN_OBJS = $(PIN_SRCS:src/%.c=$(BUILD)/%.o)

$(BUILD)/pin_test.elf: $(PIN_OBJS) stm32f411re.ld
	$(CC) $(LDFLAGS:$(TARGET).map=pin_test.map) $(PIN_OBJS) $(LDLIBS) -o $@

pin-test-flash: $(BUILD)/pin_test.elf
	openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
	        -c "program $< verify reset exit"

SQ_SRCS = src/startup.c src/system.c src/uart.c src/step_square.c
SQ_OBJS = $(SQ_SRCS:src/%.c=$(BUILD)/%.o)

$(BUILD)/step_square.elf: $(SQ_OBJS) stm32f411re.ld
	$(CC) $(LDFLAGS:$(TARGET).map=step_square.map) $(SQ_OBJS) $(LDLIBS) -o $@

square-flash: $(BUILD)/step_square.elf
	openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
	        -c "program $< verify reset exit"

table:
	python3 tools/gen_sim_table.py

clean:
	rm -rf $(BUILD)

.PHONY: all flash table clean test test-flash pin-test-flash square-flash
