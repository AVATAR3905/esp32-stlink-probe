# Blue Pill black-box logger — bare-metal build

PREFIX   = arm-none-eabi
CC       = $(PREFIX)-gcc
OBJCOPY  = $(PREFIX)-objcopy
OBJDUMP  = $(PREFIX)-objdump
SIZE     = $(PREFIX)-size

CFLAGS   = -mcpu=cortex-m3 -mthumb -Os -Wall -Wextra -ffreestanding -nostdlib -fno-builtin
LDFLAGS  = -T logger.ld -nostdlib -nostartfiles -lgcc

OBJS = startup_stm32f103xb.o main.o lib.o

all: logger.elf logger.bin

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

startup_stm32f103xb.o: startup_stm32f103xb.s
	$(CC) $(CFLAGS) -c -o $@ $<

logger.elf: $(OBJS) logger.ld
	$(CC) $(CFLAGS) -T logger.ld -nostdlib -nostartfiles -o $@ $(OBJS) -lgcc
	$(SIZE) $@

logger.bin: logger.elf
	$(OBJCOPY) -O binary $< $@

disasm: logger.elf
	$(OBJDUMP) -d $< | head -100

clean:
	rm -f *.o *.elf *.bin
