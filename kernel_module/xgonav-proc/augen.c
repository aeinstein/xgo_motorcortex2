// SPDX-License-Identifier: GPL-2.0
/* /proc/xgonav/augen        rw  Befehle an den Augengenerator schreiben; lesen: "# leser 0|1 verworfen N" und der
 *                               gespeicherte Zustand als Befehlszeilen
 * /proc/xgonav/augen_strom  r   nur Display-Daemon (root, ein Leser): blockierender Bytestrom der Befehlszeilen,
 *                               nach dem Öffnen zuerst der Zustand
 * Gezeichnet wird im Daemon (st7789/project/riderpi). Kein poll: ein Poller hinge nach rmmod an unserer Warteschlange. */
#include <linux/fs.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "xgonav-proc.h"
#include "augen-zustand.h"

static struct augen_zustand z;
static DEFINE_MUTEX(z_lock);
static DECLARE_WAIT_QUEUE_HEAD(z_wq);
static bool schliesst;

static int augen_show(struct seq_file *m, void *v)
{
	int i;

	mutex_lock(&z_lock);
	seq_printf(m, "# leser %d verworfen %u\n", z.leser, z.verworfen);
	for (i = 0; i < AUGEN_HALT_N; i++)
		if (z.halt[i][0]) seq_printf(m, "%s\n", z.halt[i]);
	mutex_unlock(&z_lock);
	return 0;
}

static int augen_open(struct inode *inode, struct file *file)
{
	return single_open(file, augen_show, NULL);
}

static ssize_t augen_write(struct file *file, const char __user *ub, size_t count, loff_t *ppos)
{
	char *buf;
	int ret;

	if (count == 0) return 0;
	if (count > AUGEN_SCHREIB_MAX) return -EINVAL;
	buf = memdup_user_nul(ub, count);
	if (IS_ERR(buf)) return PTR_ERR(buf);
	mutex_lock(&z_lock);
	ret = augen_schreiben(&z, buf, count);
	mutex_unlock(&z_lock);
	kfree(buf);
	if (ret) return -EINVAL;
	wake_up_interruptible(&z_wq);
	return count;
}

static int strom_open(struct inode *inode, struct file *file)
{
	int ret;

	mutex_lock(&z_lock);
	ret = augen_leser_an(&z);
	mutex_unlock(&z_lock);
	return ret ? -EBUSY : 0;
}

static int strom_release(struct inode *inode, struct file *file)
{
	mutex_lock(&z_lock);
	augen_leser_aus(&z);
	mutex_unlock(&z_lock);
	return 0;
}

static ssize_t strom_read(struct file *file, char __user *ub, size_t count, loff_t *ppos)
{
	char buf[256];
	unsigned int n;
	int ret;

	if (count == 0) return 0;
	for (;;) {
		if (READ_ONCE(schliesst)) return 0;
		mutex_lock(&z_lock);
		n = augen_lesen(&z, buf, min_t(size_t, count, sizeof(buf)));
		mutex_unlock(&z_lock);
		if (n) return copy_to_user(ub, buf, n) ? -EFAULT : n;
		if (file->f_flags & O_NONBLOCK) return -EAGAIN;
		ret = wait_event_interruptible(z_wq, READ_ONCE(z.voll) || READ_ONCE(schliesst));
		if (ret) return ret;
	}
}

static const struct proc_ops augen_ops = {
	.proc_open = augen_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
	.proc_write = augen_write,
};

static const struct proc_ops strom_ops = {
	.proc_open = strom_open, .proc_read = strom_read, .proc_release = strom_release,
};

int augen_init(struct proc_dir_entry *dir)
{
	BUILD_BUG_ON(AUGEN_HALT_N * AUGEN_ZEILE + 1 + AUGEN_ZEILE > AUGEN_RING);
	if (!proc_create("augen", 0666, dir, &augen_ops)) return -ENOMEM;
	if (!proc_create("augen_strom", 0400, dir, &strom_ops)) return -ENOMEM;
	return 0;
}

void augen_schliessen(void)
{
	WRITE_ONCE(schliesst, true);
	wake_up_interruptible_all(&z_wq);
}
