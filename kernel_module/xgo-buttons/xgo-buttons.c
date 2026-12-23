// SPDX-License-Identifier: GPL-2.0
/* xgo-buttons: die vier Tasten am Kopf (GPIO, gedrückt = 0).
 *
 * /proc/XGORider/buttons  r  Bitmaske als Dezimalzahl, A 1, B 2, C 4, D 8
 * A+B (genau diese zwei) aus_ms lang gehalten: der Pi fährt herunter.
 *
 * Interrupt an beiden Flanken statt Abfrage: jede Flanke schiebt das Auslesen um ENTPRELL_MS hinaus, gelesen wird also
 * erst, wenn der Kontakt ruhig ist. Ohne Tastendruck läuft hier nichts. Mit dem ESP32 hat das Modul nichts zu tun, von
 * xgo-drv braucht es nur das Verzeichnis. */
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/machine.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>

#include "../xgo-api.h"

#define TASTEN 4
#define A_UND_B 3
#define ENTPRELL_MS 20
#define CHIP "pinctrl-bcm2711"          /* GPIO-Baustein des CM4 */

/* Bis 2026-12-23 schaute der Treiber alle 200 ms einmal hin: eine flüchtige Berührung ging meist durch. Der Interrupt
 * sähe jede, deshalb muss A+B so lange stehen. */
static unsigned int aus_ms = 200;
module_param(aus_ms, uint, 0644);
MODULE_PARM_DESC(aus_ms, "A+B so lange gehalten (ms): herunterfahren");

static struct platform_device *pdev;
static struct gpio_desc *taste[TASTEN];
static int irq[TASTEN];
static unsigned int maske;
static struct proc_dir_entry *eintrag;

static struct gpiod_lookup_table pins = {
	.dev_id = "xgo-buttons",
	.table = {
		GPIO_LOOKUP_IDX(CHIP, 17, "taste", 0, GPIO_ACTIVE_LOW),
		GPIO_LOOKUP_IDX(CHIP, 22, "taste", 1, GPIO_ACTIVE_LOW),
		GPIO_LOOKUP_IDX(CHIP, 23, "taste", 2, GPIO_ACTIVE_LOW),
		GPIO_LOOKUP_IDX(CHIP, 24, "taste", 3, GPIO_ACTIVE_LOW),
		{ }
	},
};

static void aus_fn(struct work_struct *w)
{
	if (READ_ONCE(maske) != A_UND_B) return;
	pr_info("xgo-buttons: A+B, Pi fährt herunter\n");
	orderly_poweroff(true);
}
static DECLARE_DELAYED_WORK(aus_work, aus_fn);

static void lesen_fn(struct work_struct *w)
{
	unsigned int m = 0;
	int i;

	for (i = 0; i < TASTEN; i++)
		if (gpiod_get_value_cansleep(taste[i]) > 0) m |= 1u << i;
	if (m == maske) return;                     /* nur geprellt, A+B zählt weiter */
	WRITE_ONCE(maske, m);
	if (m == A_UND_B) schedule_delayed_work(&aus_work, msecs_to_jiffies(READ_ONCE(aus_ms)));
	else cancel_delayed_work(&aus_work);
}
static DECLARE_DELAYED_WORK(lesen_work, lesen_fn);

static irqreturn_t flanke(int nr, void *arg)
{
	mod_delayed_work(system_wq, &lesen_work, msecs_to_jiffies(ENTPRELL_MS));
	return IRQ_HANDLED;
}

static int buttons_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%u", READ_ONCE(maske));      /* ohne Zeilenende wie bisher */
	return 0;
}

static void abbauen(void)
{
	int i;

	proc_remove(eintrag);
	for (i = 0; i < TASTEN; i++)
		if (irq[i] > 0) free_irq(irq[i], &irq[i]);
	cancel_delayed_work_sync(&lesen_work);      /* erst danach kann aus_work nicht mehr neu starten */
	cancel_delayed_work_sync(&aus_work);
	for (i = 0; i < TASTEN; i++)
		if (!IS_ERR_OR_NULL(taste[i])) gpiod_put(taste[i]);
	platform_device_unregister(pdev);
	gpiod_remove_lookup_table(&pins);
}

static int __init xgo_buttons_init(void)
{
	int i, n, ret;

	gpiod_add_lookup_table(&pins);
	pdev = platform_device_register_simple("xgo-buttons", PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(pdev)) {
		gpiod_remove_lookup_table(&pins);
		return PTR_ERR(pdev);
	}
	for (i = 0; i < TASTEN; i++) {
		taste[i] = gpiod_get_index(&pdev->dev, "taste", i, GPIOD_IN);
		if (IS_ERR(taste[i])) {
			ret = PTR_ERR(taste[i]);
			pr_err("xgo-buttons: Taste %c: GPIO nicht zu haben (%d)\n", 'A' + i, ret);
			goto fehler;
		}
	}
	for (i = 0; i < TASTEN; i++) {
		n = gpiod_to_irq(taste[i]);
		ret = n < 0 ? n : request_irq(n, flanke, IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING, "xgo-buttons", &irq[i]);
		if (ret) {
			pr_err("xgo-buttons: Taste %c: kein Interrupt (%d)\n", 'A' + i, ret);
			goto fehler;
		}
		irq[i] = n;
	}
	eintrag = proc_create_single("buttons", 0444, xgo_proc_dir, buttons_show);
	if (!eintrag) {
		ret = -ENOMEM;
		goto fehler;
	}
	schedule_delayed_work(&lesen_work, 0);      /* beim Laden schon gedrückt */
	pr_info("xgo-buttons: vier Tasten, A+B %u ms = aus\n", aus_ms);
	return 0;

fehler:
	abbauen();
	return ret;
}

static void __exit xgo_buttons_exit(void)
{
	abbauen();
}

module_init(xgo_buttons_init);
module_exit(xgo_buttons_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Michael Balen");
MODULE_DESCRIPTION("XGO Rider: Tasten");
