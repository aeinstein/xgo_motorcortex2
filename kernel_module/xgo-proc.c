//
// Created by aeinstein on 24.01.2025.
//

#include "xgo-proc.h"
#include "xgo-vel.h"   // Fahrrahmen 0x1a/0x1b (Firmware-Patch 08-velocity)

static const struct proc_ops yaw_ops = {
	.proc_read = yaw_read,
};

static const struct proc_ops state_ops = {
	.proc_read = state_read,
};

static const struct proc_ops battery_ops = {
	.proc_read = battery_read,
};

static const struct proc_ops buttons_ops = {
	.proc_read = buttons_read,
};

static const struct proc_ops settings_ops = {
	.proc_read = settings_read,
    .proc_write = settings_write,
};

static const struct proc_ops translation_ops = {
    .proc_read = translation_read,
    .proc_write = translation_write,
};

// /proc/XGORider/imu: "seq t_ns roll pitch yaw" (Milligrad), neueste Probe
static int imu_show(struct seq_file *m, void *v) {
	struct imu_sample smp;
	unsigned long flags;

	spin_lock_irqsave(&imu_lock, flags);
	smp = imu_log[imu_seq % IMU_LOG_LEN];
	spin_unlock_irqrestore(&imu_lock, flags);
	if (smp.seq == 0) return 0;  // noch keine Probe
	seq_printf(m, "%u %llu %d %d %d\n", smp.seq, smp.t_ns, smp.roll, smp.pitch, smp.yaw);
	return 0;
}

// /proc/XGORider/imu_log: die letzten IMU_LOG_LEN Proben, älteste zuerst
static int imu_log_show(struct seq_file *m, void *v) {
	static struct imu_sample copy[IMU_LOG_LEN];   // nicht auf den Kernel-Stack (3 KB)
	static DEFINE_MUTEX(copy_lock);
	unsigned long flags;
	u32 last, first, i;

	mutex_lock(&copy_lock);
	spin_lock_irqsave(&imu_lock, flags);
	memcpy(copy, imu_log, sizeof(copy));
	last = imu_seq;
	spin_unlock_irqrestore(&imu_lock, flags);

	first = last > IMU_LOG_LEN - 1 ? last - (IMU_LOG_LEN - 1) : 1;
	for (i = first; last && i <= last; i++) {
		struct imu_sample *p = &copy[i % IMU_LOG_LEN];
		if (p->seq != i) continue;
		seq_printf(m, "%u %llu %d %d %d\n", p->seq, p->t_ns, p->roll, p->pitch, p->yaw);
	}
	mutex_unlock(&copy_lock);
	return 0;
}

// /proc/XGORider/wheels: "seq t_ns ticks11 ticks21 fw_ms" (neueste Probe aus dem Strom oder aus 0x0d, sonst leer).
// fw_ms = Firmware-millis() des Snapshots (nur mit 0x0d, sonst 0).
static int wheels_show(struct seq_file *m, void *v) {
	struct wheel_sample w;
	unsigned long flags;

	spin_lock_irqsave(&imu_lock, flags);
	w = wheel_log[wheel_seq % WHEEL_LOG_LEN];
	spin_unlock_irqrestore(&imu_lock, flags);
	if (w.seq == 0) return 0;
	seq_printf(m, "%u %llu %d %d %u\n", w.seq, w.t_ns, w.t11, w.t21, w.fw_ms);
	return 0;
}

// /proc/XGORider/body_height: "t_ns hoehe" der neuesten Strom-Probe; hoehe = (Bein A + B)/2 in Höhenbyte-Skala x 100
// (12800 = Byte 128). Leer ohne Höhe im Strom (Firmware vor caps bit5), bei stehendem Strom oder solange die Beine
// nicht gestellt sind (liegt).
static int body_height_show(struct seq_file *m, void *v) {
	unsigned long flags;
	u64 t;
	u16 h;

	spin_lock_irqsave(&imu_lock, flags);
	t = body_h_t_ns;
	h = body_h;
	spin_unlock_irqrestore(&imu_lock, flags);
	if (t == 0 || h == XGO_HOEHE_UNBEKANNT || !stream_active(ktime_get_ns())) return 0;
	seq_printf(m, "%llu %u\n", t, h);
	return 0;
}

// /proc/XGORider/wheels_log: die letzten WHEEL_LOG_LEN Proben, älteste zuerst
static int wheels_log_show(struct seq_file *m, void *v) {
	static struct wheel_sample copy[WHEEL_LOG_LEN];
	static DEFINE_MUTEX(copy_lock);
	unsigned long flags;
	u32 last, first, i;

	mutex_lock(&copy_lock);
	spin_lock_irqsave(&imu_lock, flags);
	memcpy(copy, wheel_log, sizeof(copy));
	last = wheel_seq;
	spin_unlock_irqrestore(&imu_lock, flags);

	first = last > WHEEL_LOG_LEN - 1 ? last - (WHEEL_LOG_LEN - 1) : 1;
	for (i = first; last && i <= last; i++) {
		struct wheel_sample *p = &copy[i % WHEEL_LOG_LEN];
		if (p->seq != i) continue;
		seq_printf(m, "%u %llu %d %d %u\n", p->seq, p->t_ns, p->t11, p->t21, p->fw_ms);
	}
	mutex_unlock(&copy_lock);
	return 0;
}

static int serial_stats_show(struct seq_file *m, void *v) {
	u64 last = READ_ONCE(stream_last_rx_ns);
	// imu_block: 3 = 0x0d abfragbar, 0 = nicht (nur Strom); wheels: Rad-Ticks vorhanden (Strom gesehen oder 0x0d)
	seq_printf(m, "frames %d\nbad %d\ntimeouts %d\nunsolicited %d\nimu_seq %u\nimu_hz %u\nimu_block %d\n"
		"wheels %d\nwheel_seq %u\n",
		atomic_read(&stat_frames), atomic_read(&stat_bad), atomic_read(&stat_timeouts),
		atomic_read(&stat_unsolicited), READ_ONCE(imu_seq), XGO_IMU_HZ, combo_supported ? 3 : 0,
		combo_supported || last, READ_ONCE(wheel_seq));
	// IMU/Rad-Strom (Firmware-Patch 02-pi-interface): Pakete, seq-Lücken, Sollrate, läuft (stream_active),
	// Versatz CLOCK_MONOTONIC - ESP-Zeit in µs
	seq_printf(m, "stream %d\nstream_gaps %d\nstream_hz %u\nstream_active %d\nstream_offset_us %lld\n",
		atomic_read(&stat_stream), atomic_read(&stat_stream_gaps), XGO_IMU_STREAM_HZ,
		stream_active(ktime_get_ns()),
		stream_off_ok ? (long long)div_s64(stream_off_ns, 1000) : 0LL);
	// BLE-Tunnel (Firmware-Patch 01-ble): Datensätze vom ESP32, verworfene (Ring voll), gesendete Rahmen; gemeldete IP
	seq_printf(m, "tunnel_rx %d\ntunnel_drop %d\ntunnel_tx %d\npi_ip %pI4\n",
		atomic_read(&stat_tunnel_rx), atomic_read(&stat_tunnel_drop), atomic_read(&stat_tunnel_tx),
		&XGO_PI_IP_SENT);
	return 0;
}

static int imu_open(struct inode *inode, struct file *file) { return single_open(file, imu_show, NULL); }
static int imu_log_open(struct inode *inode, struct file *file) { return single_open_size(file, imu_log_show, NULL, IMU_LOG_LEN * 64); }
static int serial_stats_open(struct inode *inode, struct file *file) { return single_open(file, serial_stats_show, NULL); }
static int wheels_open(struct inode *inode, struct file *file) { return single_open(file, wheels_show, NULL); }
static int wheels_log_open(struct inode *inode, struct file *file) { return single_open_size(file, wheels_log_show, NULL, WHEEL_LOG_LEN * 64); }
// /proc/XGORider/koerper: "seq t_ns klopf_n klopf_staerke heben flags spitze" der neuesten Strom-Probe (33-Byte-Pakete,
// caps bit6; Bedeutung in constants.h). Leer mit alter Firmware oder stehendem Strom.
static int koerper_show(struct seq_file *m, void *v) {
	struct koerper_sample k;
	unsigned long flags;
	u32 n;

	spin_lock_irqsave(&imu_lock, flags);
	n = koerper_n;
	k = koerper_log[n % KOERPER_LOG_LEN];
	spin_unlock_irqrestore(&imu_lock, flags);
	if (n == 0 || !stream_active(ktime_get_ns())) return 0;
	seq_printf(m, "%u %llu %u %u %u %u %u\n", k.seq, k.t_ns, k.klopf_n, k.klopf_staerke, k.heben, k.flags, k.spitze);
	return 0;
}
static int koerper_open(struct inode *inode, struct file *file) { return single_open(file, koerper_show, NULL); }

// /proc/XGORider/koerper_log: die letzten KOERPER_LOG_LEN Proben, älteste zuerst (Mitschnitt für die Klopfmessung)
static int koerper_log_show(struct seq_file *m, void *v) {
	static struct koerper_sample copy[KOERPER_LOG_LEN];   // nicht auf den Kernel-Stack
	static DEFINE_MUTEX(copy_lock);
	unsigned long flags;
	u32 last, first, i;

	mutex_lock(&copy_lock);
	spin_lock_irqsave(&imu_lock, flags);
	memcpy(copy, koerper_log, sizeof(copy));
	last = koerper_n;
	spin_unlock_irqrestore(&imu_lock, flags);
	first = last > KOERPER_LOG_LEN - 1 ? last - (KOERPER_LOG_LEN - 1) : 1;
	for (i = first; last && i <= last; i++) {
		struct koerper_sample *p = &copy[i % KOERPER_LOG_LEN];
		seq_printf(m, "%u %llu %u %u %u %u %u\n", p->seq, p->t_ns, p->klopf_n, p->klopf_staerke, p->heben, p->flags,
			   p->spitze);
	}
	mutex_unlock(&copy_lock);
	return 0;
}
static int koerper_log_open(struct inode *inode, struct file *file) {
	return single_open_size(file, koerper_log_show, NULL, KOERPER_LOG_LEN * 48);
}

// /proc/XGORider/akku: "mv adc_roh prozent gueltig", bei jedem Lesen frisch vom ESP32 (Register 0x1d, caps bit7);
// alte Firmware antwortet nicht -> leer.
static int akku_show(struct seq_file *m, void *v) {
	u8 b[XGO_AKKU_LEN];
	int r = read_addr_sync(XGO_AKKU, sizeof(b), b, 100);

	if (r < (int)sizeof(b)) return 0;
	seq_printf(m, "%u %u %u %u\n", b[0] | (b[1] << 8), b[2] | (b[3] << 8), b[4], b[5] & 1);
	return 0;
}
static int akku_open(struct inode *inode, struct file *file) { return single_open(file, akku_show, NULL); }

// /proc/XGORider/led_effekt schreiben: "effekt r g b periode wdh maske" (7 Zahlen 0..255, Register 0x13, caps bit7;
// Bedeutung in ARBEITSPLAN.md). Weniger oder mehr Felder: -EINVAL. Alte Firmware ignoriert das Register.
static ssize_t led_effekt_write(struct file *file, const char __user *user_buf, size_t count, loff_t *ppos) {
	char buf[48], *p, *t;
	char d[XGO_LED_EFFEKT_LEN];
	int n = 0;
	u8 v;

	if (count == 0 || count >= sizeof(buf)) return -EINVAL;
	if (copy_from_user(buf, user_buf, count)) return -EFAULT;
	buf[count] = '\0';
	p = strim(buf);
	while ((t = strsep(&p, " \t")) != NULL) {
		if (!*t) continue;
		if (n >= XGO_LED_EFFEKT_LEN || kstrtou8(t, 0, &v)) return -EINVAL;
		d[n++] = (char)v;
	}
	if (n != XGO_LED_EFFEKT_LEN) return -EINVAL;
	write_serial_data(XGO_LED_EFFEKT, d, XGO_LED_EFFEKT_LEN);
	return count;
}

static int body_height_open(struct inode *inode, struct file *file) { return single_open(file, body_height_show, NULL); }

/*
 * raw_reg (Diagnose, nur root): beliebiges Register des ESP32 *lesen*, nichts schreiben.
 *   echo "0x0b 16" > /proc/XGORider/raw_reg   (Adresse, Länge 1..MAX_DATA_LEN)
 *   cat /proc/XGORider/raw_reg                -> "0x0b 16: 00 11 22 ..." bzw. "0x0b 16: Fehler -110"
 * Gedacht für Versuche wie die Odometrie in 0x0b (Rider2-Referenzfirmware: 4 Floats
 * x, y, Kurs, Strecke); ob die Original-Firmware ein Register kennt, zeigt die Antwort.
 */
static u8 raw_addr = XGO_FIRMWARE_VERSION, raw_len = 10;

static int raw_reg_show(struct seq_file *m, void *v) {
	u8 b[MAX_DATA_LEN];
	u8 addr = READ_ONCE(raw_addr), len = READ_ONCE(raw_len);
	int r = read_addr_sync(addr, len, b, 100);
	seq_printf(m, "0x%02x %u:", addr, len);
	if (r < 0) {
		seq_printf(m, " Fehler %d\n", r);
		return 0;
	}
	for (int i = 0; i < len; i++) seq_printf(m, " %02x", b[i]);
	seq_putc(m, '\n');
	return 0;
}
static int raw_reg_open(struct inode *inode, struct file *file) { return single_open(file, raw_reg_show, NULL); }

static ssize_t raw_reg_write(struct file *file, const char __user *user_buf, size_t count, loff_t *ppos) {
	char buf[16], *p, *a;
	u8 addr, len;
	if (count == 0 || count >= sizeof(buf)) return -EINVAL;
	if (copy_from_user(buf, user_buf, count)) return -EFAULT;
	buf[count] = '\0';
	p = strim(buf);
	a = strsep(&p, " \t");
	if (!a || !p) return -EINVAL;
	p = skip_spaces(p);
	if (kstrtou8(a, 0, &addr) || kstrtou8(strim(p), 0, &len) || len == 0 || len > MAX_DATA_LEN) return -EINVAL;
	WRITE_ONCE(raw_addr, addr);
	WRITE_ONCE(raw_len, len);
	return count;
}

/*
 * lift (Firmware-Patch 03-diagnostics): Protokoll des Hebeschutzes, Register 0x19 (32 Byte, Aufbau in der Firmware
 * main.cpp fillLiftDiag), bei jedem Lesen frisch vom ESP32. Format wie raw_reg: "0x19 32: 00 11 ...".
 * Lesbar für alle (xgonav liest es nach einem Sturz); alte Firmware antwortet nicht -> "Fehler <n>".
 */
static int lift_show(struct seq_file *m, void *v) {
	u8 b[32];
	int r = read_addr_sync(0x19, sizeof(b), b, 100);
	seq_printf(m, "0x19 %zu:", sizeof(b));
	if (r < 0) {
		seq_printf(m, " Fehler %d\n", r);
		return 0;
	}
	for (size_t i = 0; i < sizeof(b); i++) seq_printf(m, " %02x", b[i]);
	seq_putc(m, '\n');
	return 0;
}
static int lift_open(struct inode *inode, struct file *file) { return single_open(file, lift_show, NULL); }

/*
 * vel, vel_limits (Firmware-Patch 08-velocity): Fahrrahmen in mm/s und °/s, Text-Format in xgo-vel.h.
 * vel schreiben = ein Rahmen auf 0x1a und Neustart des Kernel-Wächters (wie speed_x/speed_z); läuft er ab, schreibt
 * er 128 auf 0x30/0x32, das beendet in der Firmware auch den Rahmenweg. vel lesen = Zustand 0x1a frisch vom ESP32
 * (alte Firmware antwortet nicht -> "Fehler <n>"). vel_limits schreiben = 0x1b, lesen = zuletzt geschriebener Text.
 */
static char vel_limits_text[64];   /* 7 oder 9 Felder */
static int vel_abs_lim;            /* zuletzt 18-Byte-Grenzen (alpha/Drehruck des absoluten Kursziels) geschrieben */
static DEFINE_MUTEX(vel_limits_lock);

static int vel_show(struct seq_file *m, void *v) {
	u8 b[XGO_VEL_DIAG_LEN];
	char txt[80];
	int r = read_addr_sync(XGO_VEL, sizeof(b), b, 100);
	if (r < (int)sizeof(b)) {
		seq_printf(m, "Fehler %d\n", r < 0 ? r : -EIO);
		return 0;
	}
	vel_format_diag(b, READ_ONCE(vel_abs_lim), txt, sizeof(txt));
	seq_puts(m, txt);
	return 0;
}
static int vel_open(struct inode *inode, struct file *file) { return single_open(file, vel_show, NULL); }

static ssize_t vel_write(struct file *file, const char __user *user_buf, size_t count, loff_t *ppos) {
	char buffer[64];
	u8 frame[XGO_VEL_FRAME_MAX];
	int len;
	if (count == 0 || count >= sizeof(buffer)) return -EINVAL;
	if (copy_from_user(buffer, user_buf, count)) return -EFAULT;
	buffer[count] = '\0';
	len = vel_encode(buffer, frame);   /* 13, mit Reststrecke 15, absolutes Kursziel 5 Byte */
	if (len < 0) return -EINVAL;
	write_serial_data(XGO_VEL, (char *)frame, len);
	arm_motion_watchdog();
	return count;
}

static ssize_t vel_limits_read(struct file *file, char __user *user_buf, size_t count, loff_t *ppos) {
	char buffer[sizeof(vel_limits_text)];
	mutex_lock(&vel_limits_lock);
	memcpy(buffer, vel_limits_text, sizeof(buffer));
	mutex_unlock(&vel_limits_lock);
	return simple_read_from_buffer(user_buf, count, ppos, buffer, strnlen(buffer, sizeof(buffer)));
}

static ssize_t vel_limits_write(struct file *file, const char __user *user_buf, size_t count, loff_t *ppos) {
	char buffer[sizeof(vel_limits_text)];
	u8 lim[XGO_VEL_LIMITS_MAX];
	int len;
	if (count == 0 || count >= sizeof(buffer) - 1) return -EINVAL;
	if (copy_from_user(buffer, user_buf, count)) return -EFAULT;
	buffer[count] = '\0';
	len = vel_limits_encode(buffer, lim);   /* 14, mit alpha/Drehruck 18 Byte */
	if (len < 0) return -EINVAL;
	write_serial_data(XGO_VEL_LIMITS, (char *)lim, len);
	WRITE_ONCE(vel_abs_lim, len == XGO_VEL_LIMITS_MAX);
	mutex_lock(&vel_limits_lock);
	scnprintf(vel_limits_text, sizeof(vel_limits_text), "%s%s", strim(buffer), "\n");
	mutex_unlock(&vel_limits_lock);
	return count;
}

static const struct proc_ops imu_ops = {
	.proc_open = imu_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops imu_log_ops = {
	.proc_open = imu_log_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops serial_stats_ops = {
	.proc_open = serial_stats_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops wheels_ops = {
	.proc_open = wheels_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops body_height_ops = {
	.proc_open = body_height_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops koerper_ops = {
	.proc_open = koerper_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops koerper_log_ops = {
	.proc_open = koerper_log_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops akku_ops = {
	.proc_open = akku_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops led_effekt_ops = {
	.proc_write = led_effekt_write,
};
static const struct proc_ops wheels_log_ops = {
	.proc_open = wheels_log_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops lift_ops = {
	.proc_open = lift_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops vel_ops = {
	.proc_open = vel_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
	.proc_write = vel_write,
};
static const struct proc_ops vel_limits_ops = {
	.proc_read = vel_limits_read, .proc_write = vel_limits_write,
};
static const struct proc_ops raw_reg_ops = {
	.proc_open = raw_reg_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
	.proc_write = raw_reg_write,
};

/*
 * ble (nur root, Firmware-Patch 01-ble): Tunnel zum BLE-Client, den die Firmware über die Characteristic "PI"
 * durchreicht. Hier läuft das WLAN-Passwort durch, deshalb 0600.
 *   read:  blockiert, bis etwas da ist (poll geht auch), und liefert genau einen Datensatz:
 *          Byte 0 = Kennung (0 Daten, 1 BLE verbunden, 2 BLE getrennt), danach bis zu 23 Byte Daten.
 *          Der Puffer muss XGO_TUNNEL_MAX Byte fassen. 0 = Modul wird entladen.
 *   write: Bytes an den Client; kehrt zurück, wenn alles an den ESP32 gesendet ist (~5 kB/s).
 */
static ssize_t ble_read(struct file *file, char __user *user_buf, size_t count, loff_t *ppos) {
	uint8_t rec[XGO_TUNNEL_MAX];
	int n;

	if (count < XGO_TUNNEL_MAX) return -EINVAL;
	for (;;) {
		n = ble_rx_pop(rec);
		if (n) break;
		if (READ_ONCE(ble_closing)) return 0;
		if (file->f_flags & O_NONBLOCK) return -EAGAIN;
		if (wait_event_interruptible(ble_wq, READ_ONCE(ble_rx_used) || READ_ONCE(ble_closing))) return -ERESTARTSYS;
	}
	if (copy_to_user(user_buf, rec, n)) return -EFAULT;
	return n;
}

static ssize_t ble_write(struct file *file, const char __user *user_buf, size_t count, loff_t *ppos) {
	uint8_t *k;
	int r;

	if (count == 0) return 0;
	if (count > 4096) count = 4096;
	k = memdup_user(user_buf, count);
	if (IS_ERR(k)) return PTR_ERR(k);
	r = ble_tx(k, count);
	kfree(k);
	return r < 0 ? r : count;
}

static __poll_t ble_poll(struct file *file, poll_table *wait) {
	poll_wait(file, &ble_wq, wait);
	return EPOLLOUT | EPOLLWRNORM | (READ_ONCE(ble_rx_used) || READ_ONCE(ble_closing) ? EPOLLIN | EPOLLRDNORM : 0);
}

static const struct proc_ops ble_ops = {
	.proc_read = ble_read, .proc_write = ble_write, .proc_poll = ble_poll,
};

static ssize_t buttons_read(struct file *file, char __user *user_buf, size_t count, loff_t *ppos) {
	char decimal_buffer[3];
	snprintf(decimal_buffer, sizeof(decimal_buffer), "%d", XGO_Buttons);
	return simple_read_from_buffer(user_buf, count, ppos, decimal_buffer, strlen(decimal_buffer));
}

static ssize_t yaw_read(struct file *file, char __user *user_buf, size_t count, loff_t *ppos) {
	char decimal_buffer[7];
	snprintf(decimal_buffer, sizeof(decimal_buffer), "%d", current_yaw);
	return simple_read_from_buffer(user_buf, count, ppos, decimal_buffer, strlen(decimal_buffer));
}

static ssize_t battery_read(struct file *file, char __user *user_buf, size_t count, loff_t *ppos) {
	char decimal_buffer[4];
	snprintf(decimal_buffer, sizeof(decimal_buffer), "%d", battery);
	return simple_read_from_buffer(user_buf, count, ppos, decimal_buffer, strlen(decimal_buffer));
}

static ssize_t state_read(struct file *file, char __user *user_buf, size_t count, loff_t *ppos) {
	char decimal_buffer[4];
	snprintf(decimal_buffer, sizeof(decimal_buffer), "%d", operational);
	return simple_read_from_buffer(user_buf, count, ppos, decimal_buffer, strlen(decimal_buffer));
}


static ssize_t settings_read(struct file *file, char __user *user_buf, size_t count, loff_t *ppos) {
    char buffer[10];
    size_t len;

    const char *setting_name = file->f_path.dentry->d_name.name;

    // Überprüfen, welcher Wert gelesen werden soll
    if (strcmp(setting_name, "verbose") == 0) {
    	len = snprintf(buffer, sizeof(buffer), "%d\n", verbose);

    } else if (strcmp(setting_name, "low_batt_level") == 0) {
        len = snprintf(buffer, sizeof(buffer), "%d\n", XGO_LOW_BATT);

    } else if (strcmp(setting_name, "sleep_ms_on_loop") == 0) {
    	len = snprintf(buffer, sizeof(buffer), "%d\n", XGO_MS_SLEEP_ON_LOOP);

    } else if (strcmp(setting_name, "shutdown_on_low_batt") == 0) {
      	if(XGO_SHUTDOWN_ON_LOW_BATT) len = snprintf(buffer, sizeof(buffer), "1\n");
      	else len = snprintf(buffer, sizeof(buffer), "0\n");

    } else if (strcmp(setting_name, "motion_timeout_ms") == 0) {
    	len = snprintf(buffer, sizeof(buffer), "%u\n", XGO_MOTION_TIMEOUT_MS);

    } else if (strcmp(setting_name, "imu_hz") == 0) {
    	len = snprintf(buffer, sizeof(buffer), "%u\n", XGO_IMU_HZ);

    } else if (strcmp(setting_name, "imu_stream_hz") == 0) {
    	len = snprintf(buffer, sizeof(buffer), "%u\n", XGO_IMU_STREAM_HZ);

    } else if (strcmp(setting_name, "led_brightness") == 0) {
    	len = snprintf(buffer, sizeof(buffer), "%d\n", XGO_LED_BRIGHTNESS_SET);

    } else if (strcmp(setting_name, "ip_dev") == 0) {
    	len = scnprintf(buffer, sizeof(buffer), "%s\n", XGO_IP_DEV);

    } else {
        return -EINVAL; // Ungültiger Zugriff
    }

    return simple_read_from_buffer(user_buf, count, ppos, buffer, len);
}

// Zuletzt geschriebene Sollwerte für die Anzeige: Die Firmware meldet die Beinstellung nicht zurück.
#define XGO_SOLL_UNBEKANNT INT_MIN
static int soll_height = XGO_SOLL_UNBEKANNT;
static int soll_roll = XGO_SOLL_UNBEKANNT;

// height, roll: letzter Sollwert als Zahl, leer solange seit dem Laden keiner geschrieben wurde
static ssize_t translation_read(struct file *file, char __user *user_buf, size_t count, loff_t *ppos) {
    const char *setting_name = file->f_path.dentry->d_name.name;
    char buffer[16];
    int wert, len = 0;

    if (strcmp(setting_name, "height") == 0) wert = READ_ONCE(soll_height);
    else if (strcmp(setting_name, "roll") == 0) wert = READ_ONCE(soll_roll);
    else wert = XGO_SOLL_UNBEKANNT;
    if (wert != XGO_SOLL_UNBEKANNT) len = scnprintf(buffer, sizeof(buffer), "%d\n", wert);

    return simple_read_from_buffer(user_buf, count, ppos, buffer, len);
}

static ssize_t translation_write(struct file *file, const char __user *user_buf, size_t count, loff_t *ppos) {
    char buffer[8];
    const char *setting_name = file->f_path.dentry->d_name.name;
    int parsed;
    uint8_t value;

    if (count == 0 || count >= sizeof(buffer)) {
        return -EINVAL; // Eingabewert zu groß
    }

    if (copy_from_user(buffer, user_buf, count)) {
        return -EFAULT; // Fehler beim Kopieren
    }

    buffer[count] = '\0'; // Null-terminieren für Sicherheit

    // kstrtoint statt sscanf("%d") in int8_t (schrieb 4 Byte in 1-Byte-Variable)
    if (kstrtoint(strim(buffer), 10, &parsed)) {
        return -EINVAL;
    }

    if (strcmp(setting_name, "roll") == 0) {
    	// Roll-Winkel in Grad, -20..20. Die Firmware bildet 0x36 linear 0..255 -> -20..+20 ab
    	// (Mitte 128). Vorher ging "roll" auf 0x61 (Roll-Balance an/aus), negative Werte
    	// wurden abgelehnt.
    	if (parsed < -XGO_ROLL_MAX_DEG || parsed > XGO_ROLL_MAX_DEG) return -EINVAL;
    	value = (uint8_t)DIV_ROUND_CLOSEST((parsed + XGO_ROLL_MAX_DEG) * 255, 2 * XGO_ROLL_MAX_DEG);
    	write_serial_data(XGO_ROLL_ANGLE, &value, 1);
    	WRITE_ONCE(soll_roll, parsed);
    	return count;
    }
    if (parsed < 0 || parsed > 255) {
        return -EINVAL;
    }
    value = (uint8_t)parsed;

    if (strcmp(setting_name, "speed_x") == 0) {
    	write_serial_data(XGO_VX, &value, 1);
    	arm_motion_watchdog();

    } else if(strcmp(setting_name, "speed_z") == 0) {
    	write_serial_data(XGO_VYAW, &value, 1);
    	arm_motion_watchdog();

    } else if(strcmp(setting_name, "height") == 0) {
    	write_serial_data(XGO_BODYHEIGHT, &value, 1);
    	WRITE_ONCE(soll_height, parsed);

    } else if(strcmp(setting_name, "roll_balance") == 0) {
    	// 0x61 (XGO_IMU): Roll-Balance an/aus, früher unter "roll"
    	value = value ? 1 : 0;
    	write_serial_data(XGO_IMU, &value, 1);
    }

    return count;
}

static ssize_t settings_write(struct file *file, const char __user *user_buf, size_t count, loff_t *ppos) {
    char buffer[10];
    const char *setting_name = file->f_path.dentry->d_name.name;

    // Eingabedaten überprüfen und kopieren
    if (count >= sizeof(buffer)) {
        return -EINVAL; // Eingabewert zu groß
    }

    if (copy_from_user(buffer, user_buf, count)) {
        return -EFAULT; // Fehler beim Kopieren
    }

    buffer[count] = '\0'; // Null-terminieren für Sicherheit

	if(verbose & VERBOSE_PROC) pr_info("XGORider: got %s len:%zu\n", buffer, count);

    // Einstellungen abhängig vom Namen ändern
    if (strcmp(setting_name, "verbose") == 0) {
        int v;
        if (kstrtoint(strim(buffer), 0, &v)) return -EINVAL;
        verbose = v;  // Bitmaske, siehe README (1 serial, 2 gpio, 4 proc, 8 main)
        pr_info("XGORider: verbose = 0x%x", verbose);

    } else if (strcmp(setting_name, "shutdown_on_low_batt") == 0) {
        if(buffer[0] != 0x30) XGO_SHUTDOWN_ON_LOW_BATT = true;
        else XGO_SHUTDOWN_ON_LOW_BATT = false;

    } else if (strcmp(setting_name, "calibration") == 0) {
    	// Beinkalibrierung (0x04): 1 = starten (Motoren los), 0 = Nullpunkte speichern.
    	// Vorher gingen die Zeichen '0'/'1' (0x30/0x31) raus und an/aus war vertauscht;
    	// die Firmware wertet nur die Bytes 0 und 1 aus.
    	int v;
    	char b;
    	if (kstrtoint(strim(buffer), 10, &v) || (v != 0 && v != 1)) return -EINVAL;
    	b = (char)v;
    	write_serial_data(XGO_CALIBRATION, &b, 1);

    } else if (strcmp(setting_name, "pitch_calibration") == 0) {
    	// Nick-Trimm (0x09): nur "1". Die Firmware hält den Rider im Stand, wartet bis er
    	// ruhig steht, und speichert die Haltekorrektur als Trimm. Rider muss balancieren.
    	char b = 1;
    	if (strcmp(strim(buffer), "1") != 0) return -EINVAL;
    	write_serial_data(XGO_PITCH_CALIBRATION, &b, 1);

 	} else if (strcmp(setting_name, "low_batt_level") == 0) {
      	// vorher: sscanf(buffer, "%d", XGO_LOW_BATT) -> Wert statt Pointer = Oops
      	u8 v;
      	if (kstrtou8(strim(buffer), 10, &v) || v > 100) return -EINVAL;
      	XGO_LOW_BATT = v;

    } else if (strcmp(setting_name, "sleep_ms_on_loop") == 0) {
    	sscanf(buffer, "%d", &XGO_MS_SLEEP_ON_LOOP);
    	pr_info("XGORider: %d ms sleep on loop\n", XGO_MS_SLEEP_ON_LOOP);

    } else if (strcmp(setting_name, "motion_timeout_ms") == 0) {
    	unsigned int v;
    	if (kstrtouint(strim(buffer), 10, &v) || v > 60000) return -EINVAL;
    	XGO_MOTION_TIMEOUT_MS = v;
    	if (v == 0) cancel_delayed_work(&motion_wd);
    	pr_info("XGORider: motion watchdog %u ms\n", v);

    } else if (strcmp(setting_name, "imu_hz") == 0) {
    	unsigned int v;
    	if (kstrtouint(strim(buffer), 10, &v) || v > 200) return -EINVAL;
    	WRITE_ONCE(XGO_IMU_HZ, v);
    	pr_info("XGORider: IMU %u Hz\n", v);

    } else if (strcmp(setting_name, "imu_stream_hz") == 0) {
    	unsigned int v;
    	if (kstrtouint(strim(buffer), 10, &v) || v > 250) return -EINVAL;
    	WRITE_ONCE(XGO_IMU_STREAM_HZ, v);
    	pr_info("XGORider: IMU-Strom %u Hz\n", v);

    } else if (strcmp(setting_name, "led_brightness") == 0) {
    	// Firmware-Patch 06-leds: Multiplikator n/256 für alle LEDs; die Firmware merkt ihn sich nicht über einen Neustart
    	unsigned int v;
    	unsigned char b;
    	if (kstrtouint(strim(buffer), 10, &v) || v > 255) return -EINVAL;
    	b = v;
    	write_serial_data(XGO_LED_BRIGHTNESS, &b, 1);
    	XGO_LED_BRIGHTNESS_SET = v;
    	pr_info("XGORider: LED-Helligkeit %u/256\n", v);

    } else if (strcmp(setting_name, "ip_dev") == 0) {
    	// Schnittstelle, deren IPv4 der ESP32 über BLE zeigt (Firmware-Patch 01-ble); Name höchstens 8 Zeichen
    	char *name = strim(buffer);
    	if (!*name) return -EINVAL;
    	strscpy(XGO_IP_DEV, name, sizeof(XGO_IP_DEV));
    	pr_info("XGORider: IP von %s\n", XGO_IP_DEV);

    } else {
        return -EINVAL; // Ungültiger Zugriff
    }

    if(verbose & VERBOSE_PROC) pr_info("Setting '%s' wurde auf '%s' aktualisiert\n", setting_name, buffer);

    return count;
}

static ssize_t leds_write(struct file *file, const char __user *user_buf, size_t count, loff_t *ppos) {
  	if(verbose & VERBOSE_PROC) pr_info("led write %s", user_buf);
    char buffer[9];  // "#RRGGBB\n" + Null-Terminierung (vorher 8 -> buffer[8] out of bounds)
    uint8_t red, green, blue;

    // Prüfen, ob die Eingabegröße korrekt ist
    if (count < 7 || count > 8) {  // Erwartet "#RRGGBB" oder "#RRGGBB\n"
        return -EINVAL;           // Ungültige Eingabe
    }

    // Kopiere Daten aus dem Userspace in den Kernel-Puffer
    if (copy_from_user(buffer, user_buf, count)) {
        return -EFAULT;           // Fehler beim Kopieren der Daten
    }

    // Null-terminiere den String für Sicherheit
    buffer[count] = '\0';

    // Überprüfen, ob der String das erwartete Format enthält (beginnend mit '#' und gültigen hexadezimalen Zeichen)
    if (buffer[0] != '#' ||
        !isxdigit(buffer[1]) || !isxdigit(buffer[2]) ||
        !isxdigit(buffer[3]) || !isxdigit(buffer[4]) ||
        !isxdigit(buffer[5]) || !isxdigit(buffer[6])) {
        return -EINVAL;           // Ungültiges Format
    }

    // Konvertiere den Hex-String in RGB-Werte
    if (sscanf(buffer + 1, "%2hhx%2hhx%2hhx", &red, &green, &blue) != 3) {
        return -EINVAL;           // Fehler bei der Konvertierung
    }

    // Debug-Log zur Überprüfung der extrahierten RGB-Daten
    if(verbose & VERBOSE_PROC) pr_info("LED %s - RGB Werte: R=%u, G=%u, B=%u\n", file->f_path.dentry->d_name.name, red, green, blue);

    // Hier können Sie die RGB-Werte auf die spezifische LED-Ansteuerung anwenden.
    // Beispiel: LEDs aktualisieren (in Abhängigkeit vom Dateinamen)
    if (strcmp(file->f_path.dentry->d_name.name, "0") == 0) {
        leds[0][0] = red;   // Setze den LED 1 Rotwert
        leds[0][1] = green;
        leds[0][2] = blue;
        write_serial_data(XGO_LED1, leds[0], 3);

    } else if (strcmp(file->f_path.dentry->d_name.name, "1") == 0) {
        leds[1][0] = red;
        leds[1][1] = green;
        leds[1][2] = blue;
        write_serial_data(XGO_LED2, leds[1], 3);

    } else if (strcmp(file->f_path.dentry->d_name.name, "2") == 0) {
        leds[2][0] = red;
        leds[2][1] = green;
        leds[2][2] = blue;
        write_serial_data(XGO_LED3, leds[2], 3);

    } else if (strcmp(file->f_path.dentry->d_name.name, "3") == 0) {
        leds[3][0] = red;
        leds[3][1] = green;
        leds[3][2] = blue;
        write_serial_data(XGO_LED4, leds[3], 3);

    } else {
        return -EINVAL;  // Dateiname entspricht keiner bekannten LED
    }


    // Gib die Anzahl der verarbeiteten Bytes zurück
    return count;
}

static ssize_t action_write(struct file *file, const char __user *user_buf, size_t count, loff_t *ppos){
	char buffer[5];
    uint8_t action;

    // vorher ohne Längenprüfung: copy_from_user(buffer[4], ..., count) -> Kernel-Stack-Overflow
    if (count == 0 || count >= sizeof(buffer)) {
        return -EINVAL;
    }

    // Kopiere Daten aus dem Userspace in den Kernel-Puffer
    if (copy_from_user(buffer, user_buf, count)) {
        return -EFAULT;           // Fehler beim Kopieren der Daten
    }
    buffer[count] = '\0';

    if (kstrtou8(strim(buffer), 10, &action)) {
        return -EINVAL;           // Fehler bei der Konvertierung
    }

    pr_info("Action: %d", action);
	write_serial_data(XGO_ACTION, &action, 1);

  return count;
}


static const struct proc_ops led_ops = {
	.proc_write = leds_write,
};

static const struct proc_ops action_ops = {
	.proc_write = action_write,
};

static int createFilesystem(){
	proc_imu = proc_mkdir(PROC_DIR, NULL);

	if (!proc_imu) {
		destroyFilesystem();
		return -ENOMEM;
	}

    // /settings
    proc_settings = proc_mkdir("settings", proc_imu);
    proc_create("verbose", 0666, proc_settings, &settings_ops);
    proc_create("low_batt_level", 0666, proc_settings, &settings_ops);
    proc_create("shutdown_on_low_batt", 0666, proc_settings, &settings_ops);
    proc_create("sleep_ms_on_loop", 0666, proc_settings, &settings_ops);
	proc_create("calibration", 0666, proc_settings, &settings_ops);
	proc_create("pitch_calibration", 0666, proc_settings, &settings_ops);
	proc_create("motion_timeout_ms", 0666, proc_settings, &settings_ops);
	proc_create("imu_hz", 0666, proc_settings, &settings_ops);
	proc_create("imu_stream_hz", 0666, proc_settings, &settings_ops);
	proc_create("led_brightness", 0666, proc_settings, &settings_ops);
	proc_create("ip_dev", 0666, proc_settings, &settings_ops);


	proc_yaw = proc_create("yaw", 0444, proc_imu, &yaw_ops);
	proc_state = proc_create("state", 0444, proc_imu, &state_ops);
	proc_buttons = proc_create("buttons", 0444, proc_imu, &buttons_ops);
	proc_battery = proc_create("battery", 0444, proc_imu, &battery_ops);
	proc_action = proc_create("action", 0666, proc_imu, &action_ops);
    proc_speed_x = proc_create("speed_x", 0666, proc_imu, &translation_ops);
    proc_speed_z = proc_create("speed_z", 0666, proc_imu, &translation_ops);
	proc_height = proc_create("height", 0666, proc_imu, &translation_ops);
	proc_roll = proc_create("roll", 0666, proc_imu, &translation_ops);
	proc_create("roll_balance", 0666, proc_imu, &translation_ops);
	proc_create("imu", 0444, proc_imu, &imu_ops);
	proc_create("imu_log", 0444, proc_imu, &imu_log_ops);
	proc_create("serial_stats", 0444, proc_imu, &serial_stats_ops);
	proc_create("raw_reg", 0600, proc_imu, &raw_reg_ops);
	proc_create("lift", 0444, proc_imu, &lift_ops);
	proc_create("vel", 0666, proc_imu, &vel_ops);
	proc_create("vel_limits", 0666, proc_imu, &vel_limits_ops);
	proc_create("ble", 0600, proc_imu, &ble_ops);
	proc_create("wheels", 0444, proc_imu, &wheels_ops);
	proc_create("wheels_log", 0444, proc_imu, &wheels_log_ops);
	proc_create("body_height", 0444, proc_imu, &body_height_ops);
	proc_create("koerper", 0444, proc_imu, &koerper_ops);
	proc_create("koerper_log", 0444, proc_imu, &koerper_log_ops);
	proc_create("akku", 0444, proc_imu, &akku_ops);
	proc_create("led_effekt", 0222, proc_imu, &led_effekt_ops);

	if (!proc_yaw || !proc_state || !proc_battery || !proc_buttons) return -ENOMEM;


    // /leds
    proc_leds = proc_mkdir("leds", proc_imu);
	proc_led1 = proc_create("0", 0666, proc_leds, &led_ops);
	proc_led2 = proc_create("1", 0666, proc_leds, &led_ops);
	proc_led3 = proc_create("2", 0666, proc_leds, &led_ops);
	proc_led4 = proc_create("3", 0666, proc_leds, &led_ops);

	pr_info("XGORider: proc bindings created\n");
	return 0;
}

static void destroyFilesystem(){
	remove_proc_entry("yaw", proc_imu);
	remove_proc_entry("state", proc_imu);
	remove_proc_entry("buttons", proc_imu);
	remove_proc_entry("battery", proc_imu);
	remove_proc_entry("action", proc_imu);
    remove_proc_entry("speed_x", proc_imu);
	remove_proc_entry("speed_z", proc_imu);
	remove_proc_entry("height", proc_imu);
	remove_proc_entry("roll", proc_imu);
	remove_proc_entry("roll_balance", proc_imu);
	remove_proc_entry("imu", proc_imu);
	remove_proc_entry("imu_log", proc_imu);
	remove_proc_entry("serial_stats", proc_imu);
	remove_proc_entry("raw_reg", proc_imu);
	remove_proc_entry("lift", proc_imu);
	remove_proc_entry("vel", proc_imu);
	remove_proc_entry("vel_limits", proc_imu);
	remove_proc_entry("ble", proc_imu);
	remove_proc_entry("wheels", proc_imu);
	remove_proc_entry("wheels_log", proc_imu);
	remove_proc_entry("body_height", proc_imu);
	remove_proc_entry("koerper", proc_imu);
	remove_proc_entry("koerper_log", proc_imu);
	remove_proc_entry("akku", proc_imu);
	remove_proc_entry("led_effekt", proc_imu);

	remove_proc_entry("0", proc_leds);
	remove_proc_entry("1", proc_leds);
	remove_proc_entry("2", proc_leds);
	remove_proc_entry("3", proc_leds);
	remove_proc_entry("leds", proc_imu);

    remove_proc_entry("verbose", proc_settings);
    remove_proc_entry("low_batt_level", proc_settings);
    remove_proc_entry("shutdown_on_low_batt", proc_settings);
    remove_proc_entry("sleep_ms_on_loop", proc_settings);
    remove_proc_entry("calibration", proc_settings);
    remove_proc_entry("pitch_calibration", proc_settings);
    remove_proc_entry("motion_timeout_ms", proc_settings);
    remove_proc_entry("imu_hz", proc_settings);
    remove_proc_entry("imu_stream_hz", proc_settings);
    remove_proc_entry("led_brightness", proc_settings);
    remove_proc_entry("ip_dev", proc_settings);
    remove_proc_entry("settings", proc_imu);

	remove_proc_entry(PROC_DIR, NULL);
    pr_info("XGORider: proc bindings deleted\n");
}