# xgo-ortung: Schallrichtung, /proc/xgonav/{ortung,ton}. Legt seine Einträge in das Verzeichnis von xgonav-proc
# (../xgonav-api.h), deshalb muss xgonav-proc gebaut sein: make -C kernel_module baut beides in dieser Reihenfolge.
obj-m += xgo-ortung.o

KDIR ?= /lib/modules/$(shell uname -r)/build
ZIEL = /lib/modules/$(shell uname -r)/kernel/drivers/xgo

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) KBUILD_EXTRA_SYMBOLS=$(abspath $(CURDIR)/../xgonav-proc/Module.symvers) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

install:
	mkdir -p $(ZIEL)
	cp -v xgo-ortung.ko $(ZIEL)
	depmod -a

uninstall:
	rm -f $(ZIEL)/xgo-ortung.ko
	depmod -a

.PHONY: all clean install uninstall
