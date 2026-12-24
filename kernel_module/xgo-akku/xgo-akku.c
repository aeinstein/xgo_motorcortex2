// SPDX-License-Identifier: GPL-2.0
/* xgo-akku: Akku des Riders, gemessen vom ESP32.
 *
 * /proc/XGORider/battery                         r   Prozent, alle 2 s gelesen (100 bis zur ersten Antwort)
 * /proc/XGORider/akku                            r   "mv adc_roh prozent gueltig", bei jedem Lesen frisch (Register 0x1d,
 *                                                    Firmware-Patch 02, caps bit7); alte Firmware antwortet nicht -> leer
 * /proc/XGORider/settings/low_batt_level         rw  0..100 %
 * /proc/XGORider/settings/shutdown_on_low_batt   rw  1 = darunter Pi herunterfahren, 0 = nie
 *
 * Ohne dieses Modul fährt der Pi bei leerem Akku nicht von selbst herunter. */
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "../../constants.h"
#include "../xgo-api.h"
#include "akku-text.h"

#define TAKT (2 * HZ)

static u8 prozent = 100;
static u8 grenze = 8;
static bool abschalten = true;
static struct proc_dir_entry *p_battery, *p_akku, *p_grenze, *p_abschalten;

static void messen(struct work_struct *w);
/* Aufschiebbar: weckt keinen schlafenden Kern, läuft dann beim nächsten Aufwachen mit */
static DECLARE_DEFERRABLE_WORK(messung, messen);

static void messen(struct work_struct *w)
{
	u8 b;

	if (!xgo_read(XGO_BATTERY, &b, 1, 50)) {
		WRITE_ONCE(prozent, b);
		if (akku_leer(b, READ_ONCE(grenze), READ_ONCE(abschalten))) {
			pr_warn("xgo-akku: %u %%, unter %u %%: Pi fährt herunter\n", b, READ_ONCE(grenze));
			orderly_poweroff(true);
		}
	}
	queue_delayed_work(system_power_efficient_wq, &messung, TAKT);
}

static ssize_t battery_read(struct file *file, char __user *u, size_t count, loff_t *ppos)
{
	char buf[8];

	return simple_read_from_buffer(u, count, ppos, buf, scnprintf(buf, sizeof(buf), "%u", READ_ONCE(prozent)));
}

static ssize_t akku_read(struct file *file, char __user *u, size_t count, loff_t *ppos)
{
	char buf[32];
	u8 b[XGO_AKKU_LEN];

	if (*ppos) return 0;            /* eine Messung je Öffnen, nicht noch eine für das Dateiende */
	if (xgo_read(XGO_AKKU, b, sizeof(b), 100)) return 0;
	return simple_read_from_buffer(u, count, ppos, buf, akku_text(b, buf, sizeof(buf)));
}

/* Eingabe holen und mit Null abschließen */
static int holen(char *buf, size_t platz, const char __user *u, size_t count)
{
	if (count == 0 || count >= platz) return -EINVAL;
	if (copy_from_user(buf, u, count)) return -EFAULT;
	buf[count] = '\0';
	return 0;
}

static ssize_t grenze_read(struct file *file, char __user *u, size_t count, loff_t *ppos)
{
	char buf[8];

	return simple_read_from_buffer(u, count, ppos, buf, scnprintf(buf, sizeof(buf), "%u\n", READ_ONCE(grenze)));
}

static ssize_t grenze_write(struct file *file, const char __user *u, size_t count, loff_t *ppos)
{
	char buf[10];
	u8 v;
	int r = holen(buf, sizeof(buf), u, count);

	if (!r) r = akku_grenze(buf, &v);
	if (r) return r;
	WRITE_ONCE(grenze, v);
	return count;
}

static ssize_t abschalten_read(struct file *file, char __user *u, size_t count, loff_t *ppos)
{
	return simple_read_from_buffer(u, count, ppos, READ_ONCE(abschalten) ? "1\n" : "0\n", 2);
}

static ssize_t abschalten_write(struct file *file, const char __user *u, size_t count, loff_t *ppos)
{
	char buf[10];
	int r = holen(buf, sizeof(buf), u, count);

	if (r) return r;
	WRITE_ONCE(abschalten, buf[0] != '0');
	return count;
}

static const struct proc_ops battery_ops = { .proc_read = battery_read };
static const struct proc_ops akku_ops = { .proc_read = akku_read };
static const struct proc_ops grenze_ops = { .proc_read = grenze_read, .proc_write = grenze_write };
static const struct proc_ops abschalten_ops = { .proc_read = abschalten_read, .proc_write = abschalten_write };

static void abbauen(void)
{
	proc_remove(p_battery);
	proc_remove(p_akku);
	proc_remove(p_grenze);
	proc_remove(p_abschalten);
}

static int __init xgo_akku_init(void)
{
	p_battery = proc_create("battery", 0444, xgo_proc_dir, &battery_ops);
	p_akku = proc_create("akku", 0444, xgo_proc_dir, &akku_ops);
	p_grenze = proc_create("low_batt_level", 0666, xgo_proc_settings, &grenze_ops);
	p_abschalten = proc_create("shutdown_on_low_batt", 0666, xgo_proc_settings, &abschalten_ops);
	if (!p_battery || !p_akku || !p_grenze || !p_abschalten) {
		abbauen();
		return -ENOMEM;
	}
	queue_delayed_work(system_power_efficient_wq, &messung, 0);
	pr_info("xgo-akku: bereit, unter %u %% fährt der Pi herunter\n", grenze);
	return 0;
}

static void __exit xgo_akku_exit(void)
{
	cancel_delayed_work_sync(&messung);
	abbauen();
}

module_init(xgo_akku_init);
module_exit(xgo_akku_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Michael Balen");
MODULE_DESCRIPTION("XGO Rider: Akku");
