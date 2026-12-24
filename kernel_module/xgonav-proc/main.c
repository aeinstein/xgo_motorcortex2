// SPDX-License-Identifier: GPL-2.0
/* xgonav-proc: legt /proc/xgonav an. Hier wird nichts gerechnet und keine Hardware angefasst, das Modul reicht nur
 * Daten zwischen xgonav, den Diensten und der Weboberfläche weiter (docs/driver.md). */
#include <linux/init.h>
#include <linux/module.h>

#include "../xgonav-api.h"
#include "xgonav-proc.h"

struct proc_dir_entry *xgonav_proc_dir;
EXPORT_SYMBOL_GPL(xgonav_proc_dir);

static int __init xgonav_proc_init(void)
{
	int ret;

	xgonav_proc_dir = proc_mkdir("xgonav", NULL);
	if (!xgonav_proc_dir) return -ENOMEM;
	ret = augen_init(xgonav_proc_dir);
	if (ret) {
		proc_remove(xgonav_proc_dir);
		return ret;
	}
	pr_info("xgonav-proc: /proc/xgonav angelegt\n");
	return 0;
}

static void __exit xgonav_proc_exit(void)
{
	augen_schliessen();
	proc_remove(xgonav_proc_dir);           /* mit allen Einträgen darunter */
}

module_init(xgonav_proc_init);
module_exit(xgonav_proc_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Michael Balen");
MODULE_DESCRIPTION("xgonav: Schnittstellen in /proc/xgonav");
