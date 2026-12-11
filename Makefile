TARGET := stm32f103c6_cmsis_dap
BUILD_DIR := build

PREFIX ?= arm-none-eabi-
CC := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE := $(PREFIX)size

USB_VID ?= 0x1209
USB_PID ?= 0xF103
ACTIVITY_LED_ACTIVE_LOW ?= 0
POWER_LED_ACTIVE_LOW ?= 1

CPPFLAGS := -Iheaders \
            -DUSB_DEVICE_VID=$(USB_VID) \
            -DUSB_DEVICE_PID=$(USB_PID) \
            -DDAP_ACTIVITY_LED_ACTIVE_LOW=$(ACTIVITY_LED_ACTIVE_LOW) \
            -DDAP_POWER_LED_ACTIVE_LOW=$(POWER_LED_ACTIVE_LOW) \
            -DAP_RAMFUNC_ENABLE=1

CPUFLAGS := -mcpu=cortex-m3 -mthumb
CFLAGS := $(CPUFLAGS) -std=c11 -Os -flto -g3 \
          -ffreestanding -fno-builtin -ffunction-sections -fdata-sections \
          -Wall -Wextra -Wshadow -Wundef -Wconversion \
          -MMD -MP
LDFLAGS := $(CPUFLAGS) -Os -flto -nostartfiles -nostdlib \
           -Tlinker/stm32f103c6.ld \
           -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
           -Wl,-Map=$(BUILD_DIR)/$(TARGET).map
LDLIBS := -lgcc

SOURCES := \
  src/startup_stm32f103c6.c \
  src/system_stm32f1.c \
  src/dap_validate.c \
  src/JTAG_DP.c \
  src/memory.c \
  src/usb_device.c \
  src/SW_DP.c \
  src/DAP.c \
  src/uart.c \
  src/main.c

OBJECTS := $(patsubst src/%.c,$(BUILD_DIR)/%.o,$(SOURCES))
DEPS := $(OBJECTS:.o=.d)
ELF := $(BUILD_DIR)/$(TARGET).elf
BIN := $(BUILD_DIR)/$(TARGET).bin
HEX := $(BUILD_DIR)/$(TARGET).hex

.PHONY: all clean size flash-stlink flash-openocd

all: $(ELF) $(BIN) $(HEX) size

$(BUILD_DIR):
	mkdir $(BUILD_DIR)

# Keep SWD bit-banging fully unrolled and speed-optimized without LTO downgrading it to -Os
$(BUILD_DIR)/SW_DP.o: src/SW_DP.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -O3 -funroll-loops -fno-lto -c $< -o $@

$(BUILD_DIR)/%.o: src/%.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(ELF): $(OBJECTS) linker/stm32f103c6.ld
	$(CC) $(LDFLAGS) $(OBJECTS) $(LDLIBS) -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex $< $@

size: $(ELF)
	$(SIZE) $<

flash-stlink: $(BIN)
	st-flash --reset write $(BIN) 0x08000000

flash-openocd: $(ELF)
	openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
	        -c "program $(ELF) verify reset exit"

clean:
	rm -rf $(BUILD_DIR)

-include $(DEPS)