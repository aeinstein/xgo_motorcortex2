// SPDX-License-Identifier: GPL-2.0
/* xgo-ortung: Schallrichtung aus den zwei Mikrofonen, aufgenommen und gerechnet im Kernel (ortung-kern.h, docs/audio.md).
 *
 * /proc/xgonav/ortung  rw  lesen: Zustand in der ersten Zeile, dann die letzten 12 Meldungen, älteste zuerst:
 *                            nr t_ns winkel_mgrad laufzeit_ns guete_promille pegel_cdb bloecke dauer_ms
 *                          (t_ns CLOCK_MONOTONIC, winkel > 0 links, 0 = vorn oder hinten)
 *                          schreiben, eine Anweisung je Zeile:
 *                            an [KARTE]    Mikrofone öffnen (Vorgabe wm8960soundcard). Gilt, solange die Datei offen bleibt:
 *                                          stirbt der Schreiber, ist das Mikrofon aus. Belegt = -EBUSY.
 *                            aus
 *                            taub 0|1      eigener Ton läuft: nichts sammeln, danach noch nachhall_ms
 *                            NAME ZAHL     Einstellung (ort_wert in ortung-kern.h)
 * /proc/xgonav/ton     r   Tonblöcke für Sprachbefehle und Nachplappern, ein Leser; je read genau ein Satz (struct ton_satz).
 *                          Wartet auf den nächsten Block; 0 = Aufnahme aus.
 * Beide nur für root und die Gruppe gid (Vorgabe 29 = audio). Kein poll: ein Poller hinge nach rmmod an unserer
 * Warteschlange. */
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/uidgid.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#include "../xgonav-api.h"
#include "ortung-kern.h"

#define KARTE "wm8960soundcard"
#define TON_SAETZE 32           /* 0,7 s Vorrat, falls der Leser stockt */

struct ton_satz {
	u64 t_ns, pegel, ruhe, taub;
	s16 pcm[2 * ORT_BLOCK];
};

static unsigned int gid = 29;
module_param(gid, uint, 0444);
MODULE_PARM_DESC(gid, "Gruppe, die ortung und ton benutzen darf (29 = audio)");

/* Aufnahme an/aus; außen vor rechnen_lock */
static DEFINE_MUTEX(an_lock);
static struct file *besitzer;           /* geöffnete Datei, die eingeschaltet hat */
static struct file *geraet;
static struct snd_pcm_substream *strom;
static struct task_struct *faden;
static s16 *block;                      /* nur der Faden */

/* Rechenzustand, Ring und Zähler */
static DEFINE_MUTEX(rechnen_lock);
static struct ort *ort;
static struct ton_satz *ring;
static u32 ring_kopf, ring_voll, verloren, ueberlauf;
static bool ton_offen, laeuft, schluss;
static int fehler;
static DECLARE_WAIT_QUEUE_HEAD(ton_wq);

static struct proc_dir_entry *p_ortung, *p_ton;

/* ---- Aufnahme ---- */

static void block_fertig(const s16 *pcm)
{
	u64 t = ktime_get_ns();
	struct ton_satz *s;

	mutex_lock(&rechnen_lock);
	ort_block(ort, pcm, t);
	if (ton_offen) {
		if (ring_voll == TON_SAETZE) {          /* Leser zu langsam: der älteste fällt weg */
			ring_kopf = (ring_kopf + 1) % TON_SAETZE;
			ring_voll--;
			verloren++;
		}
		s = &ring[(ring_kopf + ring_voll) % TON_SAETZE];
		s->t_ns = t;
		s->pegel = ort->pegel;
		s->ruhe = ort->ruhe >> 16;
		s->taub = ort_ist_taub(ort, t);
		memcpy(s->pcm, pcm, sizeof(s->pcm));
		ring_voll++;
	}
	mutex_unlock(&rechnen_lock);
	wake_up_interruptible(&ton_wq);
}

static int aufnehmen(void *arg)
{
	snd_pcm_uframes_t da = 0;
	snd_pcm_sframes_t n = 0;

	while (!kthread_should_stop()) {
		n = snd_pcm_kernel_read(strom, block + 2 * da, ORT_BLOCK - da);
		if (n == -EPIPE) {                      /* zu spät gelesen: neu ansetzen */
			ueberlauf++;
			da = 0;
			n = snd_pcm_kernel_ioctl(strom, SNDRV_PCM_IOCTL_PREPARE, NULL);
			if (!n) continue;
		}
		if (n <= 0) break;
		da += n;
		if (da < ORT_BLOCK) continue;
		da = 0;
		block_fertig(block);
	}
	if (!kthread_should_stop()) {
		pr_warn("xgo-ortung: Aufnahme abgebrochen (%ld)\n", (long)n);
		mutex_lock(&rechnen_lock);
		fehler = n ? n : -EIO;
		laeuft = false;
		mutex_unlock(&rechnen_lock);
		wake_up_interruptible(&ton_wq);
	}
	/* kthread_stop braucht den Faden noch */
	for (;;) {
		set_current_state(TASK_INTERRUPTIBLE);
		if (kthread_should_stop()) break;
		schedule();
	}
	__set_current_state(TASK_RUNNING);
	return 0;
}

static int karte_nr(const char *id)
{
	struct snd_card *c;
	bool passt;
	int i;

	for (i = 0; i < SNDRV_CARDS; i++) {
		c = snd_card_ref(i);
		if (!c) continue;
		passt = !strcmp(c->id, id);
		snd_card_unref(c);
		if (passt) return i;
	}
	return -ENODEV;
}

static void genau(struct snd_pcm_hw_params *p, int name, unsigned int wert)
{
	struct snd_interval *i = hw_param_interval(p, name);

	i->min = i->max = wert;
	i->openmin = i->openmax = 0;
	i->integer = 1;
	i->empty = 0;
}

/* 48 kHz, 2 Kanäle, 16 Bit, eine Unterbrechung je Block; Puffer so groß es geht */
static int einstellen(void)
{
	struct snd_pcm_hw_params *p = kzalloc(sizeof(*p), GFP_KERNEL);
	struct snd_mask *zugriff;
	int i, r;

	if (!p) return -ENOMEM;
	for (i = SNDRV_PCM_HW_PARAM_FIRST_MASK; i <= SNDRV_PCM_HW_PARAM_LAST_MASK; i++) snd_mask_any(hw_param_mask(p, i));
	for (i = SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; i <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL; i++)
		snd_interval_any(hw_param_interval(p, i));
	p->rmask = ~0U;
	p->info = ~0U;
	zugriff = hw_param_mask(p, SNDRV_PCM_HW_PARAM_ACCESS);
	snd_mask_none(zugriff);
	snd_mask_set(zugriff, (__force unsigned int)SNDRV_PCM_ACCESS_RW_INTERLEAVED);
	snd_mask_none(hw_param_mask(p, SNDRV_PCM_HW_PARAM_FORMAT));
	params_set_format(p, SNDRV_PCM_FORMAT_S16_LE);
	genau(p, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
	genau(p, SNDRV_PCM_HW_PARAM_RATE, ORT_RATE);
	genau(p, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, ORT_BLOCK);
	r = snd_pcm_kernel_ioctl(strom, SNDRV_PCM_IOCTL_HW_PARAMS, p);
	kfree(p);
	return r ? r : snd_pcm_kernel_ioctl(strom, SNDRV_PCM_IOCTL_PREPARE, NULL);
}

/* unter an_lock */
static void ausschalten(void)
{
	if (!besitzer) return;
	kthread_stop(faden);
	mutex_lock(&rechnen_lock);
	laeuft = false;
	fehler = 0;
	mutex_unlock(&rechnen_lock);
	wake_up_interruptible(&ton_wq);
	snd_pcm_kernel_ioctl(strom, SNDRV_PCM_IOCTL_DROP, NULL);
	filp_close(geraet, NULL);
	besitzer = NULL;
	pr_info("xgo-ortung: aus\n");
}

/* unter an_lock. Läuft im Aufruf des Schreibers: dessen /dev und dessen Rechte gelten. */
static int einschalten(struct file *wer, const char *karte)
{
	char pfad[32];
	int nr, r;

	if (besitzer) return -EBUSY;
	nr = karte_nr(karte);
	if (nr < 0) return nr;
	snprintf(pfad, sizeof(pfad), "/dev/snd/pcmC%dD0c", nr);
	geraet = filp_open(pfad, O_RDWR | O_NONBLOCK, 0);       /* NONBLOCK: belegt = sofort Fehler statt warten */
	if (IS_ERR(geraet)) return PTR_ERR(geraet) == -EAGAIN ? -EBUSY : PTR_ERR(geraet);
	if (!S_ISCHR(file_inode(geraet)->i_mode) || imajor(file_inode(geraet)) != CONFIG_SND_MAJOR) {
		r = -ENODEV;
		goto zu;
	}
	strom = ((struct snd_pcm_file *)geraet->private_data)->substream;
	strom->f_flags &= ~O_NONBLOCK;                          /* gelesen wird wartend */
	r = einstellen();
	if (r) goto zu;
	faden = kthread_create(aufnehmen, NULL, "xgo_ortung");
	if (IS_ERR(faden)) {
		r = PTR_ERR(faden);
		goto zu;
	}
	mutex_lock(&rechnen_lock);
	ort_start(ort);
	ort->taub = false;
	fehler = 0;
	ring_voll = 0;
	laeuft = true;
	mutex_unlock(&rechnen_lock);
	besitzer = wer;
	wake_up_process(faden);
	pr_info("xgo-ortung: an (%s)\n", pfad);
	return 0;
zu:
	filp_close(geraet, NULL);
	return r;
}

/* ---- /proc/xgonav/ortung ---- */

static int ortung_show(struct seq_file *m, void *v)
{
	u32 i;

	mutex_lock(&rechnen_lock);
	seq_printf(m, "an %d fehler %d bloecke %llu meldungen %u schwach %u pegel %llu ruhe %llu taub %d ton %d verloren %u ueberlauf %u\n",
		   laeuft, fehler, ort->bloecke, ort->meldungen, ort->schwach, ort->pegel, ort->ruhe >> 16, ort->taub,
		   ton_offen, verloren, ueberlauf);
	for (i = ort->meldungen > ORT_MELDUNGEN ? ort->meldungen - ORT_MELDUNGEN : 0; i < ort->meldungen; i++) {
		const struct ort_meldung *e = &ort->m[i % ORT_MELDUNGEN];

		seq_printf(m, "%u %llu %d %d %u %d %u %u\n", e->nr, e->t_ns, e->winkel_mgrad, e->laufzeit_ns, e->guete,
			   e->pegel_cdb, e->bloecke, e->dauer_ms);
	}
	mutex_unlock(&rechnen_lock);
	return 0;
}

static int ortung_open(struct inode *inode, struct file *file)
{
	return single_open(file, ortung_show, NULL);
}

static int ortung_release(struct inode *inode, struct file *file)
{
	mutex_lock(&an_lock);
	if (besitzer == file) ausschalten();
	mutex_unlock(&an_lock);
	return single_release(inode, file);
}

static int anweisung(struct file *file, char *zeile)
{
	char *name = strsep(&zeile, " "), *wert = zeile ? strim(zeile) : NULL;
	s64 v;
	int r;

	if (!strcmp(name, "an") || !strcmp(name, "aus")) {
		mutex_lock(&an_lock);
		r = 0;
		if (name[1] == 'n') r = einschalten(file, wert && *wert ? wert : KARTE);
		else if (besitzer == file) ausschalten();
		else if (besitzer) r = -EBUSY;
		mutex_unlock(&an_lock);
		return r;
	}
	if (!wert) return -EINVAL;
	r = kstrtos64(wert, 10, &v);
	if (r) return r;
	mutex_lock(&rechnen_lock);
	if (strcmp(name, "taub")) r = ort_wert(ort, name, v);
	else if (v == 0 || v == 1) ort->taub = v;
	else r = -EINVAL;
	mutex_unlock(&rechnen_lock);
	return r;
}

static ssize_t ortung_write(struct file *file, const char __user *u, size_t count, loff_t *ppos)
{
	char *buf, *rest, *zeile;
	int r = 0;

	if (count == 0 || count > 1024) return -EINVAL;
	buf = memdup_user_nul(u, count);
	if (IS_ERR(buf)) return PTR_ERR(buf);
	rest = buf;
	while (!r && (zeile = strsep(&rest, "\n"))) {
		zeile = strim(zeile);
		if (*zeile) r = anweisung(file, zeile);
	}
	kfree(buf);
	return r ? r : count;
}

/* ---- /proc/xgonav/ton ---- */

static int ton_open(struct inode *inode, struct file *file)
{
	int r = 0;

	mutex_lock(&rechnen_lock);
	if (ton_offen) {
		r = -EBUSY;
	} else {
		ton_offen = true;
		ring_voll = 0;
	}
	mutex_unlock(&rechnen_lock);
	return r;
}

static int ton_release(struct inode *inode, struct file *file)
{
	mutex_lock(&rechnen_lock);
	ton_offen = false;
	mutex_unlock(&rechnen_lock);
	return 0;
}

static ssize_t ton_read(struct file *file, char __user *u, size_t count, loff_t *ppos)
{
	ssize_t r;

	if (count < sizeof(struct ton_satz)) return -EINVAL;
	for (;;) {
		mutex_lock(&rechnen_lock);
		if (ring_voll) {
			r = copy_to_user(u, &ring[ring_kopf], sizeof(struct ton_satz)) ? -EFAULT : sizeof(struct ton_satz);
			ring_kopf = (ring_kopf + 1) % TON_SAETZE;
			ring_voll--;
			mutex_unlock(&rechnen_lock);
			return r;
		}
		mutex_unlock(&rechnen_lock);
		if (!READ_ONCE(laeuft) || READ_ONCE(schluss)) return 0;
		if (file->f_flags & O_NONBLOCK) return -EAGAIN;
		if (wait_event_interruptible(ton_wq, READ_ONCE(ring_voll) || !READ_ONCE(laeuft) || READ_ONCE(schluss)))
			return -ERESTARTSYS;
	}
}

static const struct proc_ops ortung_ops = {
	.proc_open = ortung_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = ortung_release,
	.proc_write = ortung_write,
};

static const struct proc_ops ton_ops = {
	.proc_open = ton_open, .proc_read = ton_read, .proc_release = ton_release,
};

/* proc_remove schließt offene Dateien (release), damit ist auch die Aufnahme aus */
static void abbauen(void)
{
	WRITE_ONCE(schluss, true);
	wake_up_interruptible_all(&ton_wq);
	proc_remove(p_ortung);
	proc_remove(p_ton);
	vfree(ring);
	kfree(block);
	kfree(ort);
}

static int __init xgo_ortung_init(void)
{
	kgid_t g = make_kgid(&init_user_ns, gid);

	BUILD_BUG_ON(sizeof(struct ton_satz) != 32 + 4 * ORT_BLOCK);
	if (!gid_valid(g)) return -EINVAL;
	ort = kmalloc(sizeof(*ort), GFP_KERNEL);
	ring = vzalloc(array_size(TON_SAETZE, sizeof(*ring)));
	block = kmalloc_array(2 * ORT_BLOCK, sizeof(*block), GFP_KERNEL);
	if (!ort || !ring || !block) goto fehlt;
	ort_init(ort);
	p_ton = proc_create("ton", 0440, xgonav_proc_dir, &ton_ops);
	p_ortung = proc_create("ortung", 0664, xgonav_proc_dir, &ortung_ops);
	if (!p_ton || !p_ortung) goto fehlt;
	proc_set_user(p_ton, GLOBAL_ROOT_UID, g);
	proc_set_user(p_ortung, GLOBAL_ROOT_UID, g);
	pr_info("xgo-ortung: bereit, Mikrofone aus\n");
	return 0;
fehlt:
	abbauen();
	return -ENOMEM;
}

static void __exit xgo_ortung_exit(void)
{
	abbauen();
}

module_init(xgo_ortung_init);
module_exit(xgo_ortung_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Michael Balen");
MODULE_DESCRIPTION("XGO Rider: Schallrichtung aus zwei Mikrofonen");
