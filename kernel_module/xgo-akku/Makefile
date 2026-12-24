# xgo-akku: Akku, /proc/XGORider/{battery,akku,settings/low_batt_level,settings/shutdown_on_low_batt}. Liest über xgo-drv
# (../xgo-api.h), deshalb muss xgo-drv gebaut sein (../Module.symvers): make -C kernel_module baut beides.
obj-m += xgo-akku.o

KDIR ?= /lib/modules/$(shell uname -r)/build
ZIEL = /lib/modules/$(shell uname -r)/kernel/drivers/xgo

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) KBUILD_EXTRA_SYMBOLS=$(abspath $(CURDIR)/../Module.symvers) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

install:
	mkdir -p $(ZIEL)
	cp -v xgo-akku.ko $(ZIEL)
	depmod -a

uninstall:
	rm -f $(ZIEL)/xgo-akku.ko
	depmod -a

.PHONY: all clean install uninstall
