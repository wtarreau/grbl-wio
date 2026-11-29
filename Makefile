# grbl-wio - grblHAL on the Wio Terminal (SAMD51P19A)
#
#   make              builds build/<APP>.{elf,bin,uf2}
#   make flash-uf2    copies the UF2 to the bootloader's drive (UF2_DIR)
#   make flash        uploads with bossac (PORT), through the 1200 bps touch
#
# APP selects the program: "grbl" (grblHAL, the default) or "bringup" (board
# test).

APP       ?= grbl
CROSS     ?= arm-none-eabi-
CC        := $(CROSS)gcc
OBJCOPY   := $(CROSS)objcopy
SIZE      := $(CROSS)size
PYTHON    ?= python3

ESPUX     ?= ../espux
TINYUSB   ?= tinyusb

BUILD     := build/$(APP)
PORT      ?= /dev/ttyACM0
UF2_DIR   ?= /media/$(USER)/Arduino
BOSSAC    ?= bossac

CPUFLAGS  := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
CFLAGS    := $(CPUFLAGS) -O2 -g -std=gnu11 -Wall -Wextra -Wno-unused-parameter \
             -ffunction-sections -fdata-sections -fno-common \
             -D__SAMD51P19A__ -D__SAMD51__ -DDONT_USE_CMSIS_INIT \
             -I. -Isrc -Icmsis/core -Icmsis/samd51/include \
             -I$(ESPUX)/include -I$(TINYUSB)/src
LDFLAGS   := $(CPUFLAGS) -Tld/samd51p19a.ld -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(APP).map \
             --specs=nano.specs -u _printf_float -Wl,--print-memory-usage
LDLIBS    := -lm

# the board support shared by all programs
BSP_SRC   := src/startup_samd51.c src/clock.c src/syscalls.c src/usb.c src/lcd.c src/keys.c \
             $(ESPUX)/lib/font8x16.c
USB_SRC   := $(TINYUSB)/src/tusb.c $(TINYUSB)/src/common/tusb_fifo.c \
             $(TINYUSB)/src/device/usbd.c \
             $(TINYUSB)/src/class/cdc/cdc_device.c \
             $(TINYUSB)/src/portable/microchip/samd/dcd_samd.c

ifeq ($(APP),bringup)
APP_SRC   := src/bringup.c
endif
ifeq ($(APP),grbl)
APP_SRC   := src/main.c src/driver.c src/usb_serial.c src/flash.c src/ui.c $(wildcard grbl/*.c)
# the board's default settings, ahead of the core's config.h
CFLAGS    += -include src/grbl_defaults.h
endif

SRC       := $(BSP_SRC) $(USB_SRC) $(APP_SRC)
# objects named after their path so that equal basenames do not collide
OBJ       := $(patsubst %.c,$(BUILD)/obj/%.o,$(subst ../,up/,$(SRC)))

all: $(BUILD)/$(APP).uf2

$(BUILD)/obj/up/%.o: ../%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -c -o $@ $<

# the core is not -Wextra clean
$(BUILD)/obj/grbl/%.o: grbl/%.c
	@mkdir -p $(dir $@)
	$(CC) $(filter-out -Wextra,$(CFLAGS)) -Wno-format -Wno-unused-but-set-variable -MMD -c -o $@ $<

$(BUILD)/obj/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -c -o $@ $<

$(BUILD)/$(APP).elf: $(OBJ) ld/samd51p19a.ld
	$(CC) $(LDFLAGS) -o $@ $(OBJ) $(LDLIBS)
	$(SIZE) $@

$(BUILD)/$(APP).bin: $(BUILD)/$(APP).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/$(APP).uf2: $(BUILD)/$(APP).bin
	$(PYTHON) tools/uf2conv.py $< $@ 0x4000

flash-uf2: $(BUILD)/$(APP).uf2
	@test -d $(UF2_DIR) || { echo "$(UF2_DIR) not mounted: double-tap the reset switch"; exit 1; }
	cp $< $(UF2_DIR)/ && sync

flash: $(BUILD)/$(APP).bin
	-stty -F $(PORT) 1200 && sleep 2
	$(BOSSAC) -i -d --port=$(notdir $(PORT)) -U -i --offset=0x4000 -w -v $< -R

clean:
	rm -rf build

.PHONY: all flash flash-uf2 clean

-include $(OBJ:.o=.d)
