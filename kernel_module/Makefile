obj-m += xgo-drv.o

KERNEL_DRIVERS = /lib/modules/$(shell uname -r)/kernel/drivers

all:
	make -C /lib/modules/$(shell uname -r)/build M=$(CURDIR) modules
	$(MAKE) -C xgo-buttons
	$(MAKE) -C xgo-leds
	$(MAKE) -C xgo-akku
	$(MAKE) -C xgo-bluetooth
	$(MAKE) -C xgonav-proc
	$(MAKE) -C xgo-ortung

clean:
	make -C /lib/modules/$(shell uname -r)/build M=$(CURDIR) clean
	$(MAKE) -C xgo-buttons clean
	$(MAKE) -C xgo-leds clean
	$(MAKE) -C xgo-akku clean
	$(MAKE) -C xgo-bluetooth clean
	$(MAKE) -C xgonav-proc clean
	$(MAKE) -C xgo-ortung clean

install:
		mkdir -p $(KERNEL_DRIVERS)/xgo
		cp -rv xgo-drv.ko $(KERNEL_DRIVERS)/xgo
		depmod -a
		$(MAKE) -C xgo-buttons install
		$(MAKE) -C xgo-leds install
		$(MAKE) -C xgo-akku install
		$(MAKE) -C xgo-bluetooth install
		$(MAKE) -C xgonav-proc install
		$(MAKE) -C xgo-ortung install

uninstall:
		rm $(KERNEL_DRIVERS)/xgo/xgo-drv.ko
		$(MAKE) -C xgo-buttons uninstall
		$(MAKE) -C xgo-leds uninstall
		$(MAKE) -C xgo-akku uninstall
		$(MAKE) -C xgo-bluetooth uninstall
		$(MAKE) -C xgonav-proc uninstall
		$(MAKE) -C xgo-ortung uninstall
		rmdir $(KERNEL_DRIVERS)/xgo
