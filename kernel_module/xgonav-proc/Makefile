# xgonav-proc: /proc/xgonav/ (Schnittstellen zwischen xgonav und seinen Diensten), unabhängig von xgo-drv.
# Einzeln bauen und laden: make && sudo make install && sudo modprobe xgonav-proc
obj-m += xgonav-proc.o
xgonav-proc-y := main.o augen.o

KDIR ?= /lib/modules/$(shell uname -r)/build
ZIEL = /lib/modules/$(shell uname -r)/kernel/drivers/xgo

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

install:
	mkdir -p $(ZIEL)
	cp -v xgonav-proc.ko $(ZIEL)
	depmod -a

uninstall:
	rm -f $(ZIEL)/xgonav-proc.ko
	depmod -a

.PHONY: all clean install uninstall
