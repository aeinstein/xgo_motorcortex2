//
// Created by aeinstein on 24.01.2025.
//
// Lesepfad (2026-11): synchrone Requests mit completion statt msleep(200),
// Reader liest blockweise und läuft ohne Pausen durch. IMU und Räder kommen als Strom der
// Firmware (Typ 0x14, stream_frame); abgefragt werden nur noch Zustand, Akku (Modul xgo-akku) und, ohne Strom, 0x0d und der Kurs.
//

#include "xgo-serial.h"


struct message {
    char *data;
    size_t len;
    struct list_head list;
};

static LIST_HEAD(send_queue);     // Nachrichtenschlange
static DEFINE_MUTEX(queue_lock);  // Sperre zur Synchronisation


// Funktion zum Öffnen der seriellen Schnittstelle
static int open_serial_port(void) {
    pr_info("XGORider: open %s\n", SERIAL_PORT);
    serial_file = filp_open(SERIAL_PORT, O_RDWR | O_NOCTTY | O_SYNC, 0);

    if (IS_ERR(serial_file)) {
        pr_err("XGORider: Failed to open serial device: %ld\n", PTR_ERR(serial_file));
        return PTR_ERR(serial_file);
    }

    pr_info("Serial device opened successfully\n");

    reader_thread = kthread_run(read_loop, NULL, "xgo_serial_rx");
    if(IS_ERR(reader_thread)) {
        pr_err("XGORider: Fehler beim Starten des Kernel-Threads\n");
        return PTR_ERR(reader_thread);
    }

    return 0;
}

static void send_read_request(uint8_t addr, uint8_t len) {
    const uint8_t mode = 0x02;
    uint8_t sum_data = 255 - ((0x09 + mode + addr + len) % 256);
    unsigned char cmd[] = {0x55, 0x00, 0x09, mode, addr, len, sum_data, 0x00, 0xAA};

    if(verbose & VERBOSE_SERIAL) {
        pr_info("XGORider: read addr 0x%02X len %u\n", addr, len);
    }
    addToSendQueue(cmd, sizeof(cmd));
}

/*
 * Liest len Bytes ab addr. Blockiert bis die Antwort da ist oder timeout_ms.
 * Rückgabe: Anzahl Bytes (>= len) oder -ETIMEDOUT/-EIO/-EINTR.
 */
static int read_addr_sync(uint8_t addr, uint8_t len, uint8_t *out, unsigned int timeout_ms) {
    int ret;
    long left;

    if (len == 0 || len > MAX_DATA_LEN) return -EINVAL;
    if (IS_ERR_OR_NULL(serial_file)) return -ENODEV;

    if (mutex_lock_interruptible(&read_lock)) return -EINTR;

    spin_lock(&resp_lock);
    pending_addr = addr;
    resp_len = 0;
    reinit_completion(&resp_done);
    spin_unlock(&resp_lock);

    send_read_request(addr, len);

    left = wait_for_completion_timeout(&resp_done, msecs_to_jiffies(timeout_ms));

    spin_lock(&resp_lock);
    if (!left) {
        ret = -ETIMEDOUT;
    } else if (resp_len < len) {
        ret = -EIO;
    } else {
        memcpy(out, resp_data, len);
        ret = resp_len;
    }
    pending_addr = -1;
    spin_unlock(&resp_lock);

    if (ret == -ETIMEDOUT) {
        atomic_inc(&stat_timeouts);
        if (verbose & VERBOSE_SERIAL) pr_warn("XGORider: timeout addr 0x%02X\n", addr);
    }

    mutex_unlock(&read_lock);
    return ret;
}

enum queue_kind { Q_READ, Q_WRITE, Q_FINAL };
static bool enqueue(const char *cmd, size_t len, enum queue_kind kind);

static int write_frame(const size_t addr, const char *buffer, const size_t len, enum queue_kind kind){
    int value_sum = 0;
    unsigned char cmd[MAX_DATA_LEN + 8];

    if (len > MAX_DATA_LEN) return -EINVAL;

    for (uint8_t i = 0; i < len; i++) {
        value_sum += (uint8_t)buffer[i];
    }

    const int mode = 0x01;
    int sum_data = ((len + 0x08) + mode + addr + value_sum) % 256;
    sum_data = 255 - sum_data;

    cmd[0] = 0x55;
    cmd[1] = 0x00;
    cmd[2] = len + 0x08;
    cmd[3] = mode;
    cmd[4] = addr;

    for (uint8_t i = 0; i < len; i++) {
        cmd[i + 0x05] = buffer[i];
    }

    cmd[len + 0x05] = sum_data;
    cmd[len + 0x06] = 0x00;
    cmd[len + 0x07] = 0xAA;

    if(verbose & VERBOSE_SERIAL) {
        pr_info("XGORider: write addr 0x%02zX len %zu\n", addr, len);
    }

    return enqueue(cmd, len + 8, kind) ? 0 : -ESHUTDOWN;
}

static int write_serial_data(const size_t addr, char *buffer, const size_t len){
    return write_frame(addr, buffer, len, Q_WRITE);
}

/*
 * Pi ist aus (Reboot-Notifier, bei poweroff, halt und reboot): Aktion 235 als letzter Schreibbefehl. Danach nimmt
 * die Schlange keine Schreibbefehle mehr an. 20 ms warten, damit die UART die 9 Byte (0,8 ms bei 115200) los ist,
 * bevor device_shutdown() und das Abschalten folgen.
 */
static void send_pi_off(void) {
    const uint8_t v = XGO_ACTION_PI_OFF;

    if (IS_ERR_OR_NULL(serial_file)) return;
    write_frame(XGO_ACTION, (const char *)&v, 1, Q_FINAL);
    msleep(20);
}

// Treiber geladen: 233 hebt "Pi fährt herunter" (234) und "Pi aus" (235) auf, auch wenn xgonav nicht startet.
static void send_pi_on(void) {
    uint8_t v = XGO_ACTION_PI_ON;
    write_serial_data(XGO_ACTION, (char *)&v, 1);
}

// ---- IMU/Rad-Strom (nur Reader-Thread) -------------------------------------
#define STREAM_TX_NS(len) ((u64)((len) + 8) * 10 * NSEC_PER_SEC / 115200)   // 34 bzw. 36 Byte bei 115200 8N1
#define STREAM_WIN_NS (2ULL * NSEC_PER_SEC)

static u16 stream_seq_last;
static bool stream_seq_ok;
static u32 stream_tus_last;
static u64 stream_tus_hi;
static s64 stream_win_min;
static u64 stream_win_start;

static u32 le32(const uint8_t *b) {
    return (u32)b[0] | ((u32)b[1] << 8) | ((u32)b[2] << 16) | ((u32)b[3] << 24);
}

/*
 * Ein Strom-Paket: Messzeit der Firmware (t_us) auf CLOCK_MONOTONIC abbilden und als IMU- und Radprobe ablegen.
 * Versatz = Empfang - Übertragungsdauer - t_us; Wartezeiten (Firmware-loop, UART, Reader) machen ihn nur größer,
 * also gilt das Minimum: sofort, wenn ein kleinerer kommt, und je ~2 s das Minimum des letzten Fensters
 * (führt die Drift der ESP-Uhr nach).
 */
static void stream_frame(const uint8_t *b, uint8_t len, u64 t_rx) {
    u16 seq = (u16)(b[0] | (b[1] << 8));
    u32 tus = le32(b + 2);
    u64 tus64;
    s64 cand;
    struct imu_sample s;
    struct wheel_sample w;
    unsigned long flags;

    atomic_inc(&stat_stream);
    if (stream_seq_ok && (u16)(seq - stream_seq_last) != 1) atomic_inc(&stat_stream_gaps);
    stream_seq_last = seq;
    stream_seq_ok = true;

    if (stream_off_ok && tus < stream_tus_last) {
        if (stream_tus_last - tus > 0x80000000u) {
            stream_tus_hi += 1ULL << 32;              // micros() lief über (~71 min)
        } else {
            stream_tus_hi = 0;                        // ESP neu gestartet: Zeitbezug neu
            stream_off_ok = false;
        }
    }
    stream_tus_last = tus;
    tus64 = stream_tus_hi + tus;
    cand = (s64)(t_rx - STREAM_TX_NS(len)) - (s64)(tus64 * 1000);
    if (!stream_off_ok) {
        stream_off_ns = stream_win_min = cand;
        stream_win_start = t_rx;
        stream_off_ok = true;
    } else {
        if (cand < stream_win_min) stream_win_min = cand;
        if (cand < stream_off_ns) stream_off_ns = cand;
        if (t_rx - stream_win_start >= STREAM_WIN_NS) {
            stream_off_ns = stream_win_min;
            stream_win_min = cand;
            stream_win_start = t_rx;
        }
    }

    s.t_ns = (u64)((s64)(tus64 * 1000) + stream_off_ns);
    s.roll = f32le_to_milli(b + 6);
    s.pitch = f32le_to_milli(b + 10);
    s.yaw = f32le_to_milli(b + 14);
    // Kurs für /proc/yaw: ganze Grad, abgeschnitten wie Register 0x68, und wie dessen Abfrage nur balancierend
    if (operational == 0x01) WRITE_ONCE(current_yaw, (int16_t)(s.yaw / 1000));
    w.t_ns = s.t_ns;
    w.t11 = (s32)le32(b + 18);
    w.t21 = (s32)le32(b + 22);
    w.fw_ms = (u32)div_u64(tus64, 1000);

    spin_lock_irqsave(&imu_lock, flags);
    if (len >= XGO_STREAM_LEN_HOEHE) {            // Körperhöhe (caps bit5): neueste Probe mit Messzeit
        body_h_t_ns = s.t_ns;
        body_h = (u16)(b[26] | (b[27] << 8));
    }
    s.seq = ++imu_seq;
    imu_log[s.seq % IMU_LOG_LEN] = s;
    if (len >= XGO_STREAM_LEN_PET) {              // Klopfen, Hebeschutz, Flags, Beschleunigungsspitze (caps bit6)
        struct koerper_sample *k = &koerper_log[++koerper_n % KOERPER_LOG_LEN];
        k->seq = s.seq;
        k->t_ns = s.t_ns;
        k->klopf_n = b[28];
        k->klopf_staerke = b[29];
        k->heben = b[30];
        k->flags = b[31];
        k->spitze = b[32];
    }
    w.seq = ++wheel_seq;
    wheel_log[w.seq % WHEEL_LOG_LEN] = w;
    WRITE_ONCE(stream_last_rx_ns, t_rx);
    spin_unlock_irqrestore(&imu_lock, flags);
}

// ---- BLE-Tunnel (Firmware-Patch 01-ble) ----------------------------------------
// Reader-Thread: eine Nutzlast (Kennung + Daten) als Datensatz ablegen. Ist der Ring voll (niemand liest
// /proc/XGORider/ble), wird sie verworfen und gezählt.
static void tunnel_frame(const uint8_t *b, uint8_t n) {
    unsigned int i;

    spin_lock(&ble_lock);
    if (ble_rx_used + n + 1 > BLE_RX_SIZE) {
        atomic_inc(&stat_tunnel_drop);
    } else {
        ble_rx[(ble_rx_head + ble_rx_used) % BLE_RX_SIZE] = n;
        for (i = 0; i < n; i++) ble_rx[(ble_rx_head + ble_rx_used + 1 + i) % BLE_RX_SIZE] = b[i];
        WRITE_ONCE(ble_rx_used, ble_rx_used + n + 1);
        atomic_inc(&stat_tunnel_rx);
    }
    spin_unlock(&ble_lock);
    wake_up_interruptible(&ble_wq);
}

// Ältesten Datensatz holen: Rückgabe Länge (1..XGO_TUNNEL_MAX), 0 = leer. out fasst XGO_TUNNEL_MAX Byte.
static int ble_rx_pop(uint8_t *out) {
    unsigned int i, n = 0;

    spin_lock(&ble_lock);
    if (ble_rx_used) {
        n = ble_rx[ble_rx_head];
        for (i = 0; i < n; i++) out[i] = ble_rx[(ble_rx_head + 1 + i) % BLE_RX_SIZE];
        ble_rx_head = (ble_rx_head + n + 1) % BLE_RX_SIZE;
        WRITE_ONCE(ble_rx_used, ble_rx_used - n - 1);
    }
    spin_unlock(&ble_lock);
    return n;
}

// Bytes an den BLE-Client: in Stücken zu BLE_CHUNK mit Kennung 0 auf Register 0x17, BLE_TX_GAP_US Abstand.
static int ble_tx(const uint8_t *data, size_t len) {
    char cmd[XGO_TUNNEL_MAX];
    size_t off = 0;

    if (IS_ERR_OR_NULL(serial_file)) return -ENODEV;
    if (mutex_lock_interruptible(&ble_tx_lock)) return -EINTR;
    while (off < len) {
        size_t n = len - off < BLE_CHUNK ? len - off : BLE_CHUNK;

        cmd[0] = 0;
        memcpy(cmd + 1, data + off, n);
        write_serial_data(XGO_TUNNEL, cmd, n + 1);
        atomic_inc(&stat_tunnel_tx);
        off += n;
        usleep_range(BLE_TX_GAP_US, BLE_TX_GAP_US + 1000);
    }
    mutex_unlock(&ble_tx_lock);
    return 0;
}

// Vollständiger, prüfsummenkorrekter Frame im rx_buf.
static void handle_frame(void) {
    uint8_t dlen = rx_LEN - 8;

    atomic_inc(&stat_frames);

    // vor dem Vergleich mit pending_addr: ein Tunnelrahmen ist nie die Antwort auf eine Leseanfrage
    if (rx_TYPE == XGO_TUNNEL_TYPE) {
        if (rx_ADDR == XGO_TUNNEL && dlen >= 1 && dlen <= XGO_TUNNEL_MAX) tunnel_frame(rx_buf, dlen);
        return;
    }

    if (rx_TYPE == XGO_STREAM_TYPE && rx_ADDR == XGO_STREAM && (dlen == XGO_STREAM_LEN || dlen == XGO_STREAM_LEN_HOEHE || dlen == XGO_STREAM_LEN_PET)) {
        stream_frame(rx_buf, dlen, ktime_get_ns());
        return;
    }

    spin_lock(&resp_lock);
    if ((int)rx_ADDR == pending_addr) {
        memcpy(resp_data, rx_buf, dlen);
        resp_len = dlen;
        pending_addr = -1;
        complete(&resp_done);
    } else {
        // z. B. verspätete Antwort nach Timeout
        atomic_inc(&stat_unsolicited);
    }
    spin_unlock(&resp_lock);

    if (verbose & VERBOSE_SERIAL) {
        pr_info("XGORider: rx addr 0x%02X type 0x%02X len %u\n", rx_ADDR, rx_TYPE, dlen);
    }
}

static void parser_reset(bool bad) {
    if (bad) atomic_inc(&stat_bad);
    rx_FLAG = 0;
    rx_COUNT = 0;
    rx_ADDR = 0;
    rx_LEN = 0;
}

// Frame: 55 00 LEN TYPE ADDR DATA[LEN-8] CHECK 00 AA
static void parse_byte(uint8_t num) {
    switch (rx_FLAG) {
    case 0:
        if (num == 0x55) rx_FLAG = 1;
        break;

    case 1:
        if (num == 0x00) rx_FLAG = 2;
        else if (num != 0x55) rx_FLAG = 0;
        break;

    case 2:
        // vorher ungeprüft: LEN > 40 schrieb über rx_data[32] hinaus
        if (num < 9 || num > MAX_DATA_LEN + 8) {
            parser_reset(true);
            break;
        }
        rx_LEN = num;
        rx_FLAG = 3;
        break;

    case 3:
        rx_TYPE = num;
        rx_FLAG = 4;
        break;

    case 4:
        rx_ADDR = num;
        rx_COUNT = 0;
        rx_FLAG = 5;
        break;

    case 5:
        rx_buf[rx_COUNT++] = num;
        if (rx_COUNT >= rx_LEN - 8) rx_FLAG = 6;
        break;

    case 6: {
        unsigned int sum = rx_LEN + rx_TYPE + rx_ADDR;
        for (uint8_t j = 0; j < rx_LEN - 8; j++) sum += rx_buf[j];
        if (num == (uint8_t)(255 - (sum % 256))) {
            rx_FLAG = 7;
        } else {
            if (verbose & VERBOSE_SERIAL) pr_warn("XGORider: wrong checksum\n");
            parser_reset(true);
        }
        break;
    }

    case 7:
        if (num == 0x00) rx_FLAG = 8;
        else parser_reset(true);
        break;

    case 8:
        if (num == 0xAA) {
            handle_frame();
            parser_reset(false);
        } else {
            parser_reset(true);
        }
        break;

    default:
        parser_reset(true);
    }
}

static int read_loop(void *data) {
    uint8_t buf[64];

    while (!kthread_should_stop()) {
        loff_t pos = 0;
        ssize_t n = kernel_read(serial_file, buf, sizeof(buf), &pos);

        if (n <= 0) {
            // mit "stty min 0 time 1" (rc.local) kehrt read nach 100 ms leer zurück
            if (n < 0 && n != -EAGAIN && n != -EINTR) msleep(10);
            continue;
        }
        for (ssize_t i = 0; i < n; i++) parse_byte(buf[i]);
    }

    return 0;
}

static void stop_read_loop(void) {
    if(!IS_ERR_OR_NULL(reader_thread)) {
        kthread_stop(reader_thread);
        reader_thread = NULL;
    }
}

// IEEE754 float (little endian, wie vom ESP32 gesendet) -> Tausendstel, ohne FPU.
static s32 f32le_to_milli(const uint8_t *b) {
    u32 bits = (u32)b[0] | ((u32)b[1] << 8) | ((u32)b[2] << 16) | ((u32)b[3] << 24);
    int sign = bits >> 31;
    int exp = (bits >> 23) & 0xff;
    u64 man = bits & 0x7fffff;
    s64 v;
    int sh;

    if (exp == 0) return 0;                 // 0 / denormal (praktisch 0)
    if (exp == 0xff) return sign ? S32_MIN : S32_MAX;   // inf/nan

    man |= 0x800000;                        // implizite 1
    man *= 1000;                            // < 2^35
    sh = exp - 150;                         // Wert = man * 2^sh
    if (sh >= 0) {
        if (sh > 27) return sign ? S32_MIN : S32_MAX;
        v = (s64)(man << sh);
    } else if (sh < -62) {
        v = 0;
    } else {
        v = (s64)((man + (1ULL << (-sh - 1))) >> -sh);   // gerundet
    }
    if (v > S32_MAX) v = S32_MAX;
    return sign ? (s32)-v : (s32)v;
}

// Leseanfrage zur Sende-Warteschlange hinzufügen
static bool addToSendQueue(const char *cmd, size_t len) {
    return enqueue(cmd, len, Q_READ);
}

// Nachricht zur Sende-Warteschlange hinzufügen. Nach Q_FINAL (send_pi_off) werden Schreibbefehle verworfen (false).
static bool enqueue(const char *cmd, size_t len, enum queue_kind kind) {
    struct message *new_msg;

    // Speicher für neue Nachricht reservieren
    new_msg = kmalloc(sizeof(*new_msg), GFP_KERNEL);
    if (!new_msg) {
        pr_err("XGORider: Speicherzuweisung für Nachricht fehlgeschlagen\n");
        return false;
    }

    new_msg->data = kmalloc(len, GFP_KERNEL);
    if (!new_msg->data) {
        pr_err("XGORider: Speicherzuweisung für Nachrichtendaten fehlgeschlagen\n");
        kfree(new_msg);
        return false;
    }

    memcpy(new_msg->data, cmd, len);
    new_msg->len = len;

    // Nachricht zur Warteschlange hinzufügen
    mutex_lock(&queue_lock);
    if (pi_down && kind != Q_READ) {
        mutex_unlock(&queue_lock);
        kfree(new_msg->data);
        kfree(new_msg);
        return false;
    }
    if (kind == Q_FINAL) pi_down = true;
    list_add_tail(&new_msg->list, &send_queue);
    mutex_unlock(&queue_lock);

    doQueue();
    return true;
}

// Funktion: Nachrichten aus der Sende-Warteschlange verarbeiten
static void doQueue(void) {
    struct message *msg, *tmp;
    loff_t pos = 0;

    mutex_lock(&queue_lock);

    // Alle Nachrichten in der Warteschlange durchlaufen
    list_for_each_entry_safe(msg, tmp, &send_queue, list) {
        // Nachricht senden
        kernel_write(serial_file, msg->data, msg->len, &pos);

        // Nachricht aus der Warteschlange entfernen und Speicher freigeben
        list_del(&msg->list);
        kfree(msg->data);
        kfree(msg);
    }

    mutex_unlock(&queue_lock);
}
