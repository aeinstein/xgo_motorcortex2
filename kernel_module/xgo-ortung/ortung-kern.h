/* Schallrichtung aus zwei Mikrofonen, nur mit ganzen Zahlen: Tor, Kreuzspektrum, Laufzeitsuche, Winkel. Dasselbe wie
 * Ortung.feed in xgonav/ortung.py (Verfahren: docs/audio.md). Eigene Datei, damit tests/test_xgo_ortung.py denselben Code
 * im Userspace gegen Python hält. Sperren setzt der Aufrufer. Braucht 64 Bit (__int128). */
#ifndef ORTUNG_KERN_H
#define ORTUNG_KERN_H

#include "ortung-tabellen.h"

#define ORT_NT (2 * ORT_NS + 1)
#define ORT_FFT_BITS 6          /* Nachkommabits der FFT: |Z| <= 2^24,5, passt mit 2^6 in 32 Bit */
#define ORT_MELDUNGEN 12
#define ORT_BLOCK_NS (ORT_BLOCK * 1000000000ULL / ORT_RATE)

struct ort_meldung {
	u32 nr;
	u64 t_ns;               /* CLOCK_MONOTONIC, Ende des Fensters */
	s32 winkel_mgrad;       /* > 0 links */
	s32 laufzeit_ns;        /* > 0: links zuerst */
	u32 guete;              /* Promille */
	s32 pegel_cdb;          /* 0,01 dB über dem Ruhepegel */
	u32 bloecke, dauer_ms;
};

struct ort {
	/* Einstellungen (ort_wert); f_*: aus den dB-Werten gerechnete Faktoren mit 16 Nachkommabits */
	u32 on_db10, off_db10, fenster, min_bloecke, pause, warm_bloecke, guete_min, nachhall_ms, abstand_ms;
	u32 hoch, runter;       /* Ruhepegel je Block, Millionstel */
	u32 laufzeit_max_ns;    /* Mikrofonabstand / Schallgeschwindigkeit */
	s32 versatz_ns, seite;
	u64 min_pegel, f_on, f_off;
	/* Zustand */
	bool angelernt, taub;
	u32 warm, n, luecke, meldungen, schwach;
	u64 bloecke, pegel, ruhe;       /* ruhe mit 16 Nachkommabits */
	u64 t0, spitze, wieder_ab, taub_bis;
	s64 sr[ORT_NB], si[ORT_NB];
	s32 zr[ORT_BLOCK], zi[ORT_BLOCK];
	struct ort_meldung m[ORT_MELDUNGEN];
};

/* log2(x) mit 16 Nachkommabits, x > 0 */
static s32 ort_log2(u64 x)
{
	int n = fls64(x) - 1, i;
	u64 m = n > 31 ? x >> (n - 31) : x << (31 - n);         /* 1..2 mit 31 Nachkommabits */
	s32 r = n << 16;

	for (i = 15; i >= 0; i--) {
		m = (m * m) >> 31;
		if (m >> 32) {
			m >>= 1;
			r += 1 << i;
		}
	}
	return r;
}

/* 2^-y mit 30 Nachkommabits, y >= 0 mit 16 */
static u32 ort_pow2neg(u32 y)
{
	u64 r = 1u << 30;
	int i;

	if ((y >> 16) > 30) return 0;
	for (i = 0; i < 16; i++)
		if (y & (0x8000 >> i)) r = (r * ort_pow2_tab[i] + (1 << 29)) >> 30;
	return r >> (y >> 16);
}

/* 10^(db10 / 100) mit 16 Nachkommabits, db10 = Zehntel-dB, 0..600 */
static u64 ort_faktor(u32 db10)
{
	u32 y = db10 * 217706 / 100, n = (y >> 16) + 1;         /* log2(10) / 100 * 2^16 */

	return ((u64)ort_pow2neg((n << 16) - y) << n) >> 14;
}

static void ort_leeren(struct ort *o)
{
	memset(o->sr, 0, sizeof(o->sr));
	memset(o->si, 0, sizeof(o->si));
	o->n = o->luecke = 0;
	o->spitze = 0;
}

/* Vor jeder Aufnahme: Ruhepegel neu lernen. Meldungen und Zähler bleiben. */
static void ort_start(struct ort *o)
{
	ort_leeren(o);
	o->angelernt = false;
	o->warm = o->warm_bloecke;
	o->wieder_ab = o->taub_bis = 0;
}

static void ort_init(struct ort *o)
{
	memset(o, 0, sizeof(*o));
	o->on_db10 = 90;
	o->off_db10 = 30;
	o->fenster = 47;
	o->min_bloecke = 24;
	o->pause = 12;
	o->warm_bloecke = 25;
	o->guete_min = 400;
	o->nachhall_ms = 300;
	o->hoch = 1000;
	o->runter = 200000;
	o->laufzeit_max_ns = 11079;
	o->versatz_ns = -2200;
	o->seite = 1;
	o->f_on = ort_faktor(o->on_db10);
	o->f_off = ort_faktor(o->off_db10);
	ort_start(o);
}

/* Einstellung setzen. 0, -EINVAL (Name unbekannt) oder -ERANGE. */
static int ort_wert(struct ort *o, const char *name, s64 v)
{
	const struct { const char *name; u32 *ziel; u32 von, bis; } w[] = {
		{ "on_db10", &o->on_db10, 0, 600 }, { "off_db10", &o->off_db10, 0, 600 },
		{ "fenster", &o->fenster, 1, 200 }, { "min_bloecke", &o->min_bloecke, 0, 200 },
		{ "pause", &o->pause, 0, 1000 }, { "warm", &o->warm_bloecke, 0, 1000 },
		{ "guete", &o->guete_min, 0, 1000 }, { "nachhall_ms", &o->nachhall_ms, 0, 60000 },
		{ "abstand_ms", &o->abstand_ms, 0, 60000 }, { "hoch", &o->hoch, 0, 1000000 },
		{ "runter", &o->runter, 0, 1000000 }, { "laufzeit_max_ns", &o->laufzeit_max_ns, 1000, 1000000 },
	};
	size_t i;

	for (i = 0; i < sizeof(w) / sizeof(w[0]); i++) {
		if (strcmp(name, w[i].name)) continue;
		if (v < w[i].von || v > w[i].bis) return -ERANGE;
		*w[i].ziel = v;
		o->f_on = ort_faktor(o->on_db10);
		o->f_off = ort_faktor(o->off_db10 < o->on_db10 ? o->off_db10 : o->on_db10);
		return 0;
	}
	if (!strcmp(name, "min_pegel")) {
		if (v < 0 || v > (1LL << 40)) return -ERANGE;
		o->min_pegel = v;
	} else if (!strcmp(name, "versatz_ns")) {
		if (v < -1000000 || v > 1000000) return -ERANGE;
		o->versatz_ns = v;
	} else if (!strcmp(name, "seite")) {
		if (v != 1 && v != -1) return -ERANGE;
		o->seite = v;
	} else {
		return -EINVAL;
	}
	return 0;
}

/* Mittleres Quadrat der Differenz aufeinanderfolgender Summen über je ORT_DEC Abtastwerte beider Kanäle (< 2^40) */
static u64 ort_pegel(const s16 *pcm)
{
	s32 vor = 0, s, d;
	u64 e = 0;
	int i, j, m = 0;

	for (i = 0; i + ORT_DEC <= ORT_BLOCK; i += ORT_DEC) {
		for (s = 0, j = 2 * i; j < 2 * (i + ORT_DEC); j++) s += pcm[j];
		if (i) {
			d = s - vor;
			e += (s64)d * d;
			m++;
		}
		vor = s;
	}
	return e / m;
}

static s32 ort_mul30(s64 a)
{
	return (a + (1 << 29)) >> 30;
}

static void ort_fft(s32 *re, s32 *im)
{
	int i, j, r, k, len, halb, schritt;

	for (i = 1, j = 0; i < ORT_BLOCK; i++) {
		s32 t;

		for (k = ORT_BLOCK >> 1; j & k; k >>= 1) j ^= k;
		j |= k;
		if (j <= i) continue;
		t = re[i]; re[i] = re[j]; re[j] = t;
		t = im[i]; im[i] = im[j]; im[j] = t;
	}
	for (len = 2; len <= ORT_BLOCK; len <<= 1) {
		halb = len >> 1;
		schritt = ORT_BLOCK / len;
		for (i = 0; i < ORT_BLOCK; i += len) {
			for (r = 0; r < halb; r++) {
				/* Drehfaktor cos - j sin aus einer Viertelwelle mehr */
				s64 c = ort_cos[r * schritt], s = -(s64)ort_cos[(r * schritt + 3 * ORT_BLOCK / 4) % ORT_BLOCK];
				s32 *ar = re + i + r, *ai = im + i + r, *br = ar + halb, *bi = ai + halb;
				s32 xr = ort_mul30(*br * c - *bi * s), xi = ort_mul30(*br * s + *bi * c);

				*br = *ar - xr;
				*bi = *ai - xi;
				*ar += xr;
				*ai += xi;
			}
		}
	}
}

/* Block mit Hann-Fenster ins Kreuzspektrum L * conj(R) aufnehmen (eine komplexe FFT für beide Kanäle) */
static void ort_sammeln(struct ort *o, const s16 *pcm)
{
	int i, k;

	for (i = 0; i < ORT_BLOCK; i++) {
		s64 w = (1 << 29) - (ort_cos[i] >> 1);          /* 0,5 - 0,5 cos, 30 Nachkommabits */

		o->zr[i] = (pcm[2 * i] * w + (1 << (29 - ORT_FFT_BITS))) >> (30 - ORT_FFT_BITS);
		o->zi[i] = (pcm[2 * i + 1] * w + (1 << (29 - ORT_FFT_BITS))) >> (30 - ORT_FFT_BITS);
	}
	ort_fft(o->zr, o->zi);
	for (k = 0; k < ORT_NB; k++) {
		s64 ar = o->zr[ORT_K0 + k], ai = o->zi[ORT_K0 + k];
		s64 br = o->zr[ORT_BLOCK - ORT_K0 - k], bi = o->zi[ORT_BLOCK - ORT_K0 - k];

		/* >> 8: bis 200 Blöcke passen in 64 Bit */
		o->sr[k] += (ar * bi + ai * br) >> 9;
		o->si[k] += ((ar * ar + ai * ai) - (br * br + bi * bi)) >> 10;
	}
}

/* Laufzeit (ps, > 0: links zuerst) und Güte (Promille) aus dem Kreuzspektrum */
static void ort_suchen(struct ort *o, s32 *ps, u32 *guete)
{
	s32 ur[ORT_NB], ui[ORT_NB], lg[ORT_NB], lg_max = S32_MIN;
	s64 r[ORT_NT], norm = 0, spitze, ab = 0;
	int i, k, best = 0;

	*ps = 0;
	*guete = 0;
	for (k = 0; k < ORT_NB; k++) {
		u64 a = o->sr[k] < 0 ? -o->sr[k] : o->sr[k], b = o->si[k] < 0 ? -o->si[k] : o->si[k], m;
		int schub = fls64(a | b) - 30;                  /* größerer Teil auf 30 Bit */

		if (!(a | b)) {
			lg[k] = S32_MIN;
			continue;
		}
		ur[k] = schub > 0 ? o->sr[k] >> schub : o->sr[k] * (1LL << -schub);
		ui[k] = schub > 0 ? o->si[k] >> schub : o->si[k] * (1LL << -schub);
		m = int_sqrt64((s64)ur[k] * ur[k] + (s64)ui[k] * ui[k]);
		lg[k] = ort_log2(m) + schub * 65536;
		ur[k] = (s64)ur[k] * (1 << 30) / (s64)m;
		ui[k] = (s64)ui[k] * (1 << 30) / (s64)m;
		if (lg[k] > lg_max) lg_max = lg[k];
	}
	if (lg_max == S32_MIN) return;
	for (k = 0; k < ORT_NB; k++) {
		s64 g;

		if (lg[k] == S32_MIN) {
			ur[k] = ui[k] = 0;
			continue;
		}
		g = ort_pow2neg(((u64)(lg_max - lg[k]) * ORT_EXP + (1 << 15)) >> 16);  /* Betrag^(1 - beta), größter = 1 */
		ur[k] = ort_mul30(ur[k] * g);
		ui[k] = ort_mul30(ui[k] * g);
		norm += g;
	}
	for (i = 0; i < ORT_NT; i++) {
		r[i] = 0;
		for (k = 0; k < ORT_NB; k++)
			r[i] += ((s64)ur[k] * ort_stc[i][k] + (s64)ui[k] * ort_sts[i][k]) >> 20;
		if (r[i] > r[best]) best = i;
	}
	spitze = r[best];
	if (best > 0 && best < ORT_NT - 1) {
		s64 d = r[best - 1] - r[best + 1], nenner = r[best - 1] - 2 * r[best] + r[best + 1];

		if (nenner < 0) {
			ab = d * (1 << 15) / nenner;            /* Bruchteil eines Schritts, 16 Nachkommabits */
			spitze -= (d * ab) >> 18;
		}
	}
	*ps = ORT_TAU_MAX_PS * ((s64)(best - ORT_NS) * 65536 + ab) / ((s64)ORT_NS * 65536);
	if (spitze > 0) *guete = (spitze >> 10) * 1000 / norm;
}

/* asin(x) in Milligrad, x mit 30 Nachkommabits, |x| wird auf 1 begrenzt */
static s32 ort_asin(s64 x)
{
	s64 b = x < 0 ? -x : x;
	int lo = 0, hi = ORT_SIN_N, mitte;
	s32 w;

	if (b >= ort_sin[ORT_SIN_N]) return x < 0 ? -90000 : 90000;
	while (hi - lo > 1) {
		mitte = (lo + hi) / 2;
		if (ort_sin[mitte] <= b) lo = mitte;
		else hi = mitte;
	}
	w = lo * ORT_SIN_MGRAD + (b - ort_sin[lo]) * ORT_SIN_MGRAD / (ort_sin[hi] - ort_sin[lo]);
	return x < 0 ? -w : w;
}

static bool ort_ist_taub(struct ort *o, u64 t)
{
	if (o->taub) o->taub_bis = t + o->nachhall_ms * 1000000ULL;
	return t < o->taub_bis;
}

/* Ein Block (ORT_BLOCK Stereo-Abtastwerte), t = Zeit am Ende. true = neue Meldung in o->m[(meldungen - 1) % ...]. */
static bool ort_block(struct ort *o, const s16 *pcm, u64 t)
{
	u64 pegel = ort_pegel(pcm), p16 = pegel << 16, ruhe;
	struct ort_meldung *m;
	bool offen;
	s64 lauf;
	s32 ps;
	u32 guete, n;

	o->bloecke++;
	o->pegel = pegel;
	if (!o->angelernt) {
		o->ruhe = p16;
		o->angelernt = true;
	}
	if (o->warm) {
		o->warm--;
		o->ruhe += ((s64)(p16 - o->ruhe)) / 5;
		return false;
	}
	offen = (unsigned __int128)pegel << 32 > (unsigned __int128)o->ruhe * (o->n ? o->f_off : o->f_on) && pegel > o->min_pegel;
	/* Millionstel als Bruch mit 32 Nachkommabits */
	o->ruhe += (s64)(((__int128)(s64)(p16 - o->ruhe) * ((u64)(p16 > o->ruhe ? o->hoch : o->runter) * 4295)) >> 32);
	if (offen && !o->n && (t < o->wieder_ab || ort_ist_taub(o, t))) return false;
	if (offen) {
		if (!o->n) o->t0 = t - ORT_BLOCK_NS;
		ort_sammeln(o, pcm);
		o->n++;
		o->luecke = 0;
		if (pegel > o->spitze) o->spitze = pegel;
		if (o->n < o->fenster) return false;
	}
	if (!o->n) return false;
	if (!offen && ++o->luecke <= o->pause) return false;
	n = o->n;
	if (n < o->min_bloecke || ort_ist_taub(o, t)) {
		ort_leeren(o);
		return false;
	}
	ort_suchen(o, &ps, &guete);
	pegel = o->spitze;
	ort_leeren(o);
	o->wieder_ab = t + o->abstand_ms * 1000000ULL;
	if (guete < o->guete_min) {
		o->schwach++;
		return false;
	}
	lauf = o->seite * (ps - o->versatz_ns * 1000LL);
	ruhe = o->ruhe ? o->ruhe : 1;
	m = &o->m[o->meldungen % ORT_MELDUNGEN];
	m->nr = ++o->meldungen;
	m->t_ns = t;
	m->winkel_mgrad = ort_asin(lauf * (1 << 20) / (1000LL * o->laufzeit_max_ns) * 1024);
	m->laufzeit_ns = lauf / 1000;
	m->guete = guete;
	m->pegel_cdb = ((s64)ort_log2(pegel ? pegel : 1) + 16 * 65536 - ort_log2(ruhe)) * 30103 / 6553600;
	m->bloecke = n;
	m->dauer_ms = (t - o->t0) / 1000000;
	return true;
}

#endif
