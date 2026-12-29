# SPDX-License-Identifier: GPL-2.0-only
# tops-aqm (README.md): offload image (cores 0-3) and management image from tops.c, aqm.c and sta.c.
# Needs the Xtensa dc233c toolchain of the Zephyr SDK in PATH and python3. Unit tests: make -C test (gcc).
CROSS ?= xtensa-dc233c_zephyr-elf-
PACK  ?= scripts/npu-fw-pack.py
CFLAGS = -O2 -mabi=call0 -mtext-section-literals -ffreestanding -fno-builtin -fno-jump-tables \
	 -fno-tree-loop-distribute-patterns -nostdlib -Wall -Wextra -Wno-unused-parameter
VER ?= aqm-6

all: tops-aqm-offload.img tops-aqm-mgmt.img

start.o: start.S
	$(CROSS)gcc $(CFLAGS) -c -o $@ $<

map.o: map.S
	$(CROSS)gcc $(CFLAGS) -c -o $@ $<

off-%.o: %.c aqm.h parse.h sta.h
	$(CROSS)gcc $(CFLAGS) -c -o $@ $<

mgmt-%.o: %.c aqm.h parse.h sta.h
	$(CROSS)gcc $(CFLAGS) -DMGMT -c -o $@ $<

offload.elf: start.o off-tops.o off-aqm.o off-sta.o map.o link.ld
	$(CROSS)ld -nostdlib -T link.ld -o $@ start.o off-tops.o off-aqm.o off-sta.o map.o

mgmt.elf: start.o mgmt-tops.o link.ld
	$(CROSS)ld -nostdlib -T link.ld -o $@ start.o mgmt-tops.o

%.bin: %.elf
	$(CROSS)objcopy -O binary -j .text -j .vec $< $@

dram0.bin:
	head -c 64 /dev/zero > $@

tops-aqm-offload.img: offload.bin dram0.bin
	python3 $(PACK) --role cluster --iram0 offload.bin --dram0 dram0.bin --meta version=$(VER) -o $@

tops-aqm-mgmt.img: mgmt.bin dram0.bin
	python3 $(PACK) --role mgmt --iram0 mgmt.bin --dram0 dram0.bin --meta version=$(VER) -o $@

clean:
	rm -f *.o *.elf *.bin tops-aqm-*.img
