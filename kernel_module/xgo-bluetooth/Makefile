# xgo-bluetooth: Tunnel zum BLE-Client und IP des Pi, /proc/XGORider/{ble,ble_stats,settings/ip_dev}. Braucht xgo-drv
# (../xgo-api.h), deshalb muss xgo-drv gebaut sein (../Module.symvers): make -C kernel_module baut beides.
obj-m += xgo-bluetooth.o

KDIR ?= /lib/modules/$(shell uname -r)/build
ZIEL = /lib/modules/$(shell uname -r)/kernel/drivers/xgo

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) KBUILD_EXTRA_SYMBOLS=$(abspath $(CURDIR)/../Module.symvers) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

install:
	mkdir -p $(ZIEL)
	cp -v xgo-bluetooth.ko $(ZIEL)
	depmod -a

uninstall:
	rm -f $(ZIEL)/xgo-bluetooth.ko
	depmod -a

.PHONY: all clean install uninstall
