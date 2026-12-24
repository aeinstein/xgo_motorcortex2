// SPDX-License-Identifier: GPL-2.0
/* xgo-bluetooth: Pi-Seite des BLE-Dienstes, der im ESP32 läuft (Firmware-Patch 01-ble, docs/ble.md). Das Bluetooth des Pi
 * selbst benutzt es nicht.
 *
 * /proc/XGORider/ble               rw  nur root (hier läuft das WLAN-Passwort durch). Tunnel zum BLE-Client.
 *                                      read:  wartet, bis etwas da ist, und liefert genau einen Datensatz: Byte 0 = Kennung
 *                                             (0 Daten, 1 BLE verbunden, 2 getrennt), danach bis zu 23 Byte Daten. Der
 *                                             Puffer muss XGO_TUNNEL_MAX Byte fassen. 0 = Modul wird entladen.
 *                                      write: Bytes an den Client, höchstens 4096 je Aufruf; kehrt zurück, wenn alles an
 *                                             den ESP32 gesendet ist (~5 kB/s).
 * /proc/XGORider/ble_stats         r   Datensätze vom ESP32, verworfene (Ring voll), gesendete Rahmen, gemeldete IP
 * /proc/XGORider/settings/ip_dev   rw  Schnittstelle, deren IPv4 der ESP32 über BLE zeigt
 *
 * Kein poll: eine Warteschlange dieses Moduls darf niemand mehr halten, wenn es entladen ist. */
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/inetdevice.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/rcupdate.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "../../constants.h"
#include "../xgo-api.h"
#include "tunnel.h"

#define SENDE_ABSTAND_US 4000   /* je Rahmen: der IMU-Strom behält Platz, der ESP32 kommt mit dem Weitergeben nach */
#define IP_TAKT (3 * HZ)        /* der ESP32 vergisst die Adresse nach 10 s ohne Meldung */

static struct tunnel_ring ring;
static DEFINE_SPINLOCK(ring_lock);
static DECLARE_WAIT_QUEUE_HEAD(ring_wq);
static bool schluss;            /* Modul wird entladen: wartende Leser kehren zurück */
static DEFINE_MUTEX(sende_lock);
static atomic_t n_rx = ATOMIC_INIT(0), n_drop = ATOMIC_INIT(0), n_tx = ATOMIC_INIT(0);

static char ip_dev[IFNAMSIZ] = "wlan0";
static DEFINE_MUTEX(ip_lock);
static __be32 ip_gemeldet;

static struct proc_dir_entry *p_ble, *p_stats, *p_ip_dev;

/* Aus dem Reader-Thread von xgo-drv */
static void empfangen(const u8 *satz, size_t n)
{
	bool ok;

	spin_lock(&ring_lock);
	ok = ring_rein(&ring, satz, n);
	spin_unlock(&ring_lock);
	atomic_inc(ok ? &n_rx : &n_drop);
	wake_up_interruptible(&ring_wq);
}

static size_t holen(u8 *satz)
{
	size_t n;

	spin_lock(&ring_lock);
	n = ring_raus(&ring, satz);
	spin_unlock(&ring_lock);
	return n;
}

static ssize_t ble_read(struct file *file, char __user *u, size_t count, loff_t *ppos)
{
	u8 satz[XGO_TUNNEL_MAX];
	size_t n;

	if (count < XGO_TUNNEL_MAX) return -EINVAL;
	while (!(n = holen(satz))) {
		if (READ_ONCE(schluss)) return 0;
		if (file->f_flags & O_NONBLOCK) return -EAGAIN;
		if (wait_event_interruptible(ring_wq, READ_ONCE(ring.belegt) || READ_ONCE(schluss))) return -ERESTARTSYS;
	}
	return copy_to_user(u, satz, n) ? -EFAULT : n;
}

static ssize_t ble_write(struct file *file, const char __user *u, size_t count, loff_t *ppos)
{
	u8 rahmen[XGO_TUNNEL_MAX], *daten;
	size_t weg = 0, n;
	int r = 0;

	if (count == 0) return 0;
	count = min_t(size_t, count, 4096);
	daten = memdup_user(u, count);
	if (IS_ERR(daten)) return PTR_ERR(daten);
	if (mutex_lock_interruptible(&sende_lock)) {
		kfree(daten);
		return -EINTR;
	}
	while (weg < count) {
		n = tunnel_rahmen(daten + weg, count - weg, rahmen);
		r = xgo_write(XGO_TUNNEL, rahmen, n + 1);
		if (r) break;
		atomic_inc(&n_tx);
		weg += n;
		usleep_range(SENDE_ABSTAND_US, SENDE_ABSTAND_US + 1000);
	}
	mutex_unlock(&sende_lock);
	kfree(daten);
	return r ? r : count;
}

/* Erste IPv4 der Schnittstelle ip_dev, 0 wenn sie fehlt, nicht läuft oder keine Adresse hat */
static __be32 ip_lesen(void)
{
	const struct in_ifaddr *ifa;
	struct in_device *in_dev;
	struct net_device *dev;
	__be32 ip = 0;

	rcu_read_lock();
	dev = dev_get_by_name_rcu(&init_net, ip_dev);
	if (dev && (dev->flags & IFF_UP)) {
		in_dev = __in_dev_get_rcu(dev);
		ifa = in_dev ? rcu_dereference(in_dev->ifa_list) : NULL;
		if (ifa) ip = ifa->ifa_local;
	}
	rcu_read_unlock();
	return ip;
}

static void ip_melden(struct work_struct *w);
static DECLARE_DELAYED_WORK(ip_arbeit, ip_melden);

static void ip_melden(struct work_struct *w)
{
	__be32 ip;

	mutex_lock(&ip_lock);
	ip = ip_lesen();
	mutex_unlock(&ip_lock);
	if (!xgo_write(XGO_PI_IP, &ip, sizeof(ip))) WRITE_ONCE(ip_gemeldet, ip);
	queue_delayed_work(system_power_efficient_wq, &ip_arbeit, IP_TAKT);
}

static ssize_t ip_dev_read(struct file *file, char __user *u, size_t count, loff_t *ppos)
{
	char buf[IFNAMSIZ + 1];
	int n;

	mutex_lock(&ip_lock);
	n = scnprintf(buf, sizeof(buf), "%s\n", ip_dev);
	mutex_unlock(&ip_lock);
	return simple_read_from_buffer(u, count, ppos, buf, n);
}

static ssize_t ip_dev_write(struct file *file, const char __user *u, size_t count, loff_t *ppos)
{
	char buf[IFNAMSIZ + 1], *name;

	if (count == 0 || count >= sizeof(buf)) return -EINVAL;
	if (copy_from_user(buf, u, count)) return -EFAULT;
	buf[count] = '\0';
	name = strim(buf);
	if (!dev_valid_name(name)) return -EINVAL;
	mutex_lock(&ip_lock);
	strscpy(ip_dev, name, sizeof(ip_dev));
	mutex_unlock(&ip_lock);
	mod_delayed_work(system_power_efficient_wq, &ip_arbeit, 0);
	return count;
}

static int stats_show(struct seq_file *m, void *v)
{
	__be32 ip = READ_ONCE(ip_gemeldet);

	seq_printf(m, "tunnel_rx %d\ntunnel_drop %d\ntunnel_tx %d\npi_ip %pI4\n",
		   atomic_read(&n_rx), atomic_read(&n_drop), atomic_read(&n_tx), &ip);
	return 0;
}

static const struct proc_ops ble_ops = { .proc_read = ble_read, .proc_write = ble_write };
static const struct proc_ops ip_dev_ops = { .proc_read = ip_dev_read, .proc_write = ip_dev_write };

/* Erst die Leser wecken: proc_remove wartet, bis kein Aufruf mehr läuft */
static void abbauen(void)
{
	WRITE_ONCE(schluss, true);
	wake_up_interruptible_all(&ring_wq);
	proc_remove(p_ble);
	proc_remove(p_stats);
	proc_remove(p_ip_dev);
}

static int __init xgo_bluetooth_init(void)
{
	int r;

	p_ble = proc_create("ble", 0600, xgo_proc_dir, &ble_ops);
	p_stats = proc_create_single("ble_stats", 0444, xgo_proc_dir, stats_show);
	p_ip_dev = proc_create("ip_dev", 0666, xgo_proc_settings, &ip_dev_ops);
	r = p_ble && p_stats && p_ip_dev ? xgo_tunnel_empfang(empfangen) : -ENOMEM;
	if (r) {
		abbauen();
		cancel_delayed_work_sync(&ip_arbeit);   /* ein Schreiben auf ip_dev kann sie schon gestartet haben */
		return r;
	}
	mod_delayed_work(system_power_efficient_wq, &ip_arbeit, 0);
	pr_info("xgo-bluetooth: bereit, meldet die IP von %s\n", ip_dev);
	return 0;
}

static void __exit xgo_bluetooth_exit(void)
{
	xgo_tunnel_empfang(NULL);
	abbauen();
	cancel_delayed_work_sync(&ip_arbeit);
}

module_init(xgo_bluetooth_init);
module_exit(xgo_bluetooth_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Michael Balen");
MODULE_DESCRIPTION("XGO Rider: BLE-Tunnel und IP des Pi für den ESP32");
