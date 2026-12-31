# Build: make   (needs arm-none-eabi-gcc in PATH, or CROSS=/path/to/arm-none-eabi-)
# typec5v.bin is the 128 KB factory image (bootloader + slot 0 + trailer) for ST-Link.
CROSS ?= arm-none-eabi-
CC := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
CFLAGS := -mcpu=cortex-m0plus -mthumb -Os -std=c11 -Wall -Wextra -Werror \
  -ffreestanding -fno-builtin -ffunction-sections -fdata-sections \
  -fno-unwind-tables -fno-asynchronous-unwind-tables -DSTM32G0B1xx -I. -I../i2c-scan/vendor
LDFLAGS_BOOT := -nostdlib -Wl,--gc-sections,--build-id=none,-Map=boot.map -Tboot/stm32g0b1rb_boot.ld
LDFLAGS_A := -nostdlib -Wl,--gc-sections,--build-id=none,-Map=typec5v_slot0.map -Tstm32g0b1rb_slot_a.ld
LDFLAGS_B := -nostdlib -Wl,--gc-sections,--build-id=none,-Map=typec5v_slot1.map -Tstm32g0b1rb_slot_b.ld
APP_SRC := startup.S main.c pd.c pd_phy.c
APP_DEPS := $(APP_SRC) calc.h prod.h soc.h soc_nv.h bal.h pd.h pd_phy.h ota.h ota_flash.h blog.h sys_hold.h stm32g0b1rb_slot_a.ld stm32g0b1rb_slot_b.ld

all: typec5v.bin typec5v_slot1.bin

boot.elf: boot/main.c boot/stm32g0b1rb_boot.ld startup.S ota.h ota_flash.h sys_hold.h
	$(CC) $(CFLAGS) $(LDFLAGS_BOOT) startup.S boot/main.c -lgcc -o $@
	$(CROSS)size $@

boot.bin: boot.elf
	$(OBJCOPY) -O binary $< $@

typec5v_slot0.elf: $(APP_DEPS)
	$(CC) $(CFLAGS) -DOTA_SLOT=0 $(LDFLAGS_A) $(APP_SRC) -lgcc -o $@
	$(CROSS)size $@

typec5v_slot1.elf: $(APP_DEPS)
	$(CC) $(CFLAGS) -DOTA_SLOT=1 $(LDFLAGS_B) $(APP_SRC) -lgcc -o $@
	$(CROSS)size $@

typec5v_slot0.bin: typec5v_slot0.elf
	$(OBJCOPY) -O binary $< $@

typec5v_slot1.bin: typec5v_slot1.elf
	$(OBJCOPY) -O binary $< $@
	sha256sum $@ > $@.sha256

typec5v.elf: typec5v_slot0.elf
	cp $< $@

typec5v.bin: boot.bin typec5v_slot0.bin pack_ota.py
	python3 pack_ota.py boot.bin typec5v_slot0.bin $@ --version 74 --seq 1
	sha256sum $@ > $@.sha256
	$(CROSS)size typec5v_slot0.elf boot.elf

# host tests (no hardware)
test:
	sh test/run_tests.sh

clean:
	rm -f typec5v.elf typec5v.bin typec5v.bin.sha256 typec5v.map \
	  typec5v_slot0.elf typec5v_slot0.bin typec5v_slot0.map \
	  typec5v_slot1.elf typec5v_slot1.bin typec5v_slot1.bin.sha256 typec5v_slot1.map \
	  boot.elf boot.bin boot.map
.PHONY: all clean test
