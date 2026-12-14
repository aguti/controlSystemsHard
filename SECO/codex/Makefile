CC = arm-none-eabi-gcc
CFLAGS = -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -Os -Wall -Wextra -Werror -ffreestanding -fno-builtin

firmware.elf: firmware.c stm32.ld
	$(CC) $(CFLAGS) -nostdlib -Wl,-T,stm32.ld -o $@ firmware.c -lgcc

.PHONY: flash bench start stop
flash: firmware.elf
	openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c 'program firmware.elf verify reset exit'

bench:
	openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -f bench.tcl
	python3 bench_metrics.py respuesta.csv

start:
	openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c 'init; if {[lindex [read_memory 0x20000000 32 1] 0] != 0x50494431} {error "PID firmware is not running"}; mww 0x20000004 3; shutdown'

stop:
	openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c 'init; if {[lindex [read_memory 0x20000000 32 1] 0] != 0x50494431} {error "PID firmware is not running"}; mww 0x20000004 255; shutdown'
