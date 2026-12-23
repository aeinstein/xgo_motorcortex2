// SPDX-License-Identifier: GPL-2.0
/* xgo-leds: die vier LEDs am ESP32.
 *
 * /proc/XGORider/leds/0..3                 w   "#RRGGBB"
 * /proc/XGORider/led_effekt                w   "effekt r g b periode wdh maske" (docs/LED.md, Firmware-Patch 06-leds)
 * /proc/XGORider/settings/led_brightness   rw  n/256 für alle LEDs; lesen: zuletzt geschriebener Wert, -1 = noch keiner
 *
 * Reicht nur durch, die Firmware leuchtet und animiert. Ältere Firmware ignoriert unbekannte Register. */
#include <linux/ctype.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "../../constants.h"
#include "../xgo-api.h"
#include "leds-text.h"

#define LEDS 4

static const u8 led_reg[LEDS] = { XGO_LED1, XGO_LED2, XGO_LED3, XGO_LED4 };
static struct proc_dir_entry *dir, *effekt, *hell;
static int helligkeit = -1;             /* die Firmware vergisst sie bei ihrem Neustart, hier bleibt der letzte Wert stehen */

/* Eingabe holen und mit Null abschließen */
static int holen(char *buf, size_t platz, const char __user *u, size_t count)
{
	if (count == 0 || count >= platz) return -EINVAL;
	if (copy_from_user(buf, u, count)) return -EFAULT;
	buf[count] = '\0';
	return 0;
}

static ssize_t farbe_write(struct file *file, const char __user *u, size_t count, loff_t *ppos)
{
	const u8 *reg = pde_data(file_inode(file));
	char buf[9];
	u8 rgb[3];
	int r = holen(buf, sizeof(buf), u, count);

	if (!r) r = leds_farbe(buf, count, rgb);
	if (!r) r = xgo_write(*reg, rgb, sizeof(rgb));
	return r ? r : count;
}

static ssize_t effekt_write(struct file *file, const char __user *u, size_t count, loff_t *ppos)
{
	char buf[48];
	u8 d[XGO_LED_EFFEKT_LEN];
	int r = holen(buf, sizeof(buf), u, count);

	if (!r) r = leds_effekt(buf, d);
	if (!r) r = xgo_write(XGO_LED_EFFEKT, d, sizeof(d));
	return r ? r : count;
}

static ssize_t hell_write(struct file *file, const char __user *u, size_t count, loff_t *ppos)
{
	char buf[10];
	u8 v;
	int r = holen(buf, sizeof(buf), u, count);

	if (!r && kstrtou8(strim(buf), 10, &v)) r = -EINVAL;
	if (!r) r = xgo_write(XGO_LED_BRIGHTNESS, &v, 1);
	if (r) return r;
	WRITE_ONCE(helligkeit, v);
	pr_info("xgo-leds: Helligkeit %u/256\n", v);
	return count;
}

static ssize_t hell_read(struct file *file, char __user *u, size_t count, loff_t *ppos)
{
	char buf[8];

	return simple_read_from_buffer(u, count, ppos, buf, scnprintf(buf, sizeof(buf), "%d\n", READ_ONCE(helligkeit)));
}

static const struct proc_ops farbe_ops = { .proc_write = farbe_write };
static const struct proc_ops effekt_ops = { .proc_write = effekt_write };
static const struct proc_ops hell_ops = { .proc_read = hell_read, .proc_write = hell_write };

static void abbauen(void)
{
	proc_remove(hell);
	proc_remove(effekt);
	proc_remove(dir);               /* samt 0..3 */
}

static int __init xgo_leds_init(void)
{
	char name[2] = "0";
	int i;

	dir = proc_mkdir("leds", xgo_proc_dir);
	if (!dir) return -ENOMEM;
	for (i = 0; i < LEDS; i++) {
		name[0] = '0' + i;
		if (!proc_create_data(name, 0666, dir, &farbe_ops, (void *)&led_reg[i])) goto fehler;
	}
	effekt = proc_create("led_effekt", 0222, xgo_proc_dir, &effekt_ops);
	hell = proc_create("led_brightness", 0666, xgo_proc_settings, &hell_ops);
	if (!effekt || !hell) goto fehler;
	pr_info("xgo-leds: bereit\n");
	return 0;

fehler:
	abbauen();
	return -ENOMEM;
}

static void __exit xgo_leds_exit(void)
{
	abbauen();
}

module_init(xgo_leds_init);
module_exit(xgo_leds_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Michael Balen");
MODULE_DESCRIPTION("XGO Rider: LEDs");
