MCU     = atmega328p
F_CPU   = 16000000UL
PORT    ?= /dev/ttyUSB0
BAUD    ?= 57600

CC      = avr-gcc
OBJCOPY = avr-objcopy
AVRDUDE = avrdude
CFLAGS  = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -Os -Wall -Wextra

all: nano_swire.hex

nano_swire.elf: nano_swire.c
	$(CC) $(CFLAGS) -o $@ $<

nano_swire.hex: nano_swire.elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

flash: nano_swire.hex
	$(AVRDUDE) -c arduino -p m328p -P $(PORT) -b $(BAUD) -U flash:w:$<:i

clean:
	rm -f nano_swire.elf

.PHONY: all flash clean
