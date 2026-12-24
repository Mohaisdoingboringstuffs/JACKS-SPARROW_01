# Line follower robot for the STM32F411CE "Black Pill", written in plain C
#
#   make              build the firmware: build/lfr.bin, build/lfr.hex
#   make flash-stlink write it with an ST-Link programmer
#   make flash-dfu    write it over USB with the board's DFU bootloader
#   make sim          run the control code through the simulated tracks (needs Python 3 + numpy)
#   make sweep        run the robustness sweep of the control code (several minutes)
#   make clean
#
# The ARM compiler is expected in the PATH.  If it is somewhere else, say where:
#   make TOOL_DIR=/path/to/arm-gnu-toolchain/bin/
# On Windows the tool names end in .exe: make TOOL_EXT=.exe

TOOL_DIR  ?=
TOOL_EXT  ?=
CC        := $(TOOL_DIR)arm-none-eabi-gcc$(TOOL_EXT)
OBJCOPY   := $(TOOL_DIR)arm-none-eabi-objcopy$(TOOL_EXT)
SIZE      := $(TOOL_DIR)arm-none-eabi-size$(TOOL_EXT)
HOST_CC   ?= gcc

TARGET   := lfr
BUILD    := build
LDSCRIPT := linker/STM32F411CE_FLASH.ld

CPU     := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS    := -DSTM32F411xE
INCLUDES := -Isrc -ICMSIS/Core/Include -ICMSIS/Device
CFLAGS  := $(CPU) $(DEFS) $(INCLUDES) -std=c11 -O2 -g \
           -Wall -Wextra -Wshadow -Wdouble-promotion -Wundef \
           -ffunction-sections -fdata-sections -fno-common
LDFLAGS := $(CPU) -T$(LDSCRIPT) --specs=nano.specs --specs=nosys.specs -nostartfiles \
           -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map

SRCS_C  := src/main.c src/control.c src/system_stm32f4xx.c
SRCS_S  := src/startup_stm32f411xe.s
OBJS    := $(addprefix $(BUILD)/,$(notdir $(SRCS_C:.c=.o)) $(notdir $(SRCS_S:.s=.o)))
VPATH   := src

.PHONY: all clean flash-stlink flash-dfu sim sweep

all: $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.s | $(BUILD)
	$(CC) $(CPU) -x assembler-with-cpp -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS) $(LDSCRIPT)
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD):
	mkdir -p $(BUILD)

clean:
	rm -rf $(BUILD) tools/ctlshim.so tools/__pycache__

# ---- write the program into the chip ----

flash-stlink: $(BUILD)/$(TARGET).bin
	st-flash write $< 0x08000000

# hold BOOT0 while pressing reset to start the DFU bootloader, then:
flash-dfu: $(BUILD)/$(TARGET).bin
	dfu-util -a 0 -D $< -s 0x08000000:leave

# ---- test the control code on this computer ----

tools/ctlshim.so: tools/ctlshim.c src/control.c src/control.h
	$(HOST_CC) -O2 -Wall -Wextra -std=c11 -shared -fPIC -Isrc -o $@ tools/ctlshim.c src/control.c

sim: tools/ctlshim.so
	python3 tools/sim_lfr.py

sweep: tools/ctlshim.so
	python3 tools/sweep_lfr.py
