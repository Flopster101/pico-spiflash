CC ?= cc
CFLAGS ?= -O2 -Wall -Wextra
CFLAGS += $(shell pkg-config --cflags libusb-1.0) -I../include
LDLIBS += $(shell pkg-config --libs libusb-1.0)

all: pico_reboot

pico_reboot: pico_reboot.c ../include/pico_spi_protocol.h
	$(CC) $(CFLAGS) -o $@ pico_reboot.c $(LDLIBS)

clean:
	rm -f pico_reboot
