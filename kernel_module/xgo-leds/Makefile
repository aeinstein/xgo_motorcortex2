# xgo-leds: LEDs des ESP32, /proc/XGORider/{leds/,led_effekt,settings/led_brightness}. Schreibt über xgo-drv (../xgo-api.h),
# deshalb muss xgo-drv gebaut sein (../Module.symvers): make -C kernel_module baut beides.
obj-m += xgo-leds.o

KDIR ?= /lib/modules/$(shell uname -r)/build
ZIEL = /lib/modules/$(shell uname -r)/kernel/drivers/xgo

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) KBUILD_EXTRA_SYMBOLS=$(abspath $(CURDIR)/../Module.symvers) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

install:
	mkdir -p $(ZIEL)
	cp -v xgo-leds.ko $(ZIEL)
	depmod -a

uninstall:
	rm -f $(ZIEL)/xgo-leds.ko
	depmod -a

.PHONY: all clean install uninstall
