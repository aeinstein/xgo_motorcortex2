/* Zustand und Befehlsstrom der Augen, ohne Kernel-Aufrufe: augen.c (Modul) und tests/test_xgonav_proc.py (Userspace)
 * nehmen denselben Code. Alles unter dem Lock des Aufrufers.
 *
 * Eingang: Textzeilen wie sie st7789/project/riderpi/src/augen_leben.c versteht (docs/display-emotions.md).
 *   Haltende Befehle (HALT) beschreiben einen Zustand: die letzte Zeile je Befehl bleibt gespeichert.
 *   Alles andere (ausdruck, symbol, blinzeln, ...) ist ein Ereignis: geht nur an einen Leser, der gerade da ist.
 * Ausgang: Bytestrom an den einen Leser (Display-Daemon). Beim Öffnen steht darin zuerst der gespeicherte Zustand,
 * ein neu gestarteter Daemon weiß also sofort alles. Läuft der Ring über, wird er geleert und beginnt neu mit dem
 * Zustand: verloren gehen dann Ereignisse, nie der Zustand. */
#ifndef AUGEN_ZUSTAND_H
#define AUGEN_ZUSTAND_H

#define AUGEN_ZEILE 128                 /* wie der Puffer in leben_befehl, mit Endnull */
#define AUGEN_SCHREIB_MAX 1024          /* höchstens je write */
#define AUGEN_RING 4096                 /* > Zustand (AUGEN_HALT_N * AUGEN_ZEILE) + Zeilenende + eine Zeile */

/* Reihenfolge = Reihenfolge beim Wiederholen: der Modus zuerst, "aus" setzt im Daemon Blick, Schielen, Lid und
 * Größe zurück. "an"/"aus" teilen sich Platz 0. */
enum { H_MODUS, H_FARBE, H_RATE, H_ATMEN, H_LID, H_NAH, H_GROSS, H_BLICK, H_AKKU, H_BRILLE, AUGEN_HALT_N };
static const char *const augen_halt_name[AUGEN_HALT_N] = {
	"", "farbe", "rate", "atmen", "lid", "nah", "gross", "blick", "akku", "brille",
};

struct augen_zustand {
	char halt[AUGEN_HALT_N][AUGEN_ZEILE];   /* leer = nie gesetzt */
	char ring[AUGEN_RING];
	unsigned int kopf, voll;                /* nächstes Byte für den Leser, Anzahl */
	int leser;
	unsigned int verworfen;                 /* Ereignisse ohne Leser und Überläufe des Rings */
};

static int augen_halt_index(const char *zeile)
{
	size_t n = strcspn(zeile, " ");
	int i;

	if ((n == 2 && !memcmp(zeile, "an", 2)) || (n == 3 && !memcmp(zeile, "aus", 3))) return H_MODUS;
	for (i = 1; i < AUGEN_HALT_N; i++)
		if (strlen(augen_halt_name[i]) == n && !memcmp(zeile, augen_halt_name[i], n)) return i;
	return -1;
}

static void augen_ring_dazu(struct augen_zustand *z, const char *s, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++) z->ring[(z->kopf + z->voll++) % AUGEN_RING] = s[i];
}

static void augen_ring_zeile(struct augen_zustand *z, const char *zeile)
{
	augen_ring_dazu(z, zeile, strlen(zeile));
	augen_ring_dazu(z, "\n", 1);
}

/* Ring leeren und mit dem ganzen Zustand beginnen */
static void augen_ring_neu(struct augen_zustand *z)
{
	int i;

	z->kopf = z->voll = 0;
	for (i = 0; i < AUGEN_HALT_N; i++)
		if (z->halt[i][0]) augen_ring_zeile(z, z->halt[i]);
}

/* Eine geprüfte Zeile ohne Zeilenende */
static void augen_zeile(struct augen_zustand *z, const char *zeile)
{
	int i = augen_halt_index(zeile);

	if (i >= 0) {
		strcpy(z->halt[i], zeile);          /* Länge < AUGEN_ZEILE prüft augen_schreiben */
		if (i == H_MODUS && zeile[1] == 'u')  /* "aus" */
			z->halt[H_BLICK][0] = z->halt[H_NAH][0] = z->halt[H_LID][0] = z->halt[H_GROSS][0] = 0;
	}
	if (!z->leser) {
		if (i < 0) z->verworfen++;
		return;
	}
	if (z->voll + strlen(zeile) + 1 > AUGEN_RING) {
		z->verworfen++;
		augen_ring_neu(z);
		/* Der Leser kann mitten in einer Zeile stehen: mit einem Zeilenende davor bleibt der Rest für sich */
		z->kopf = AUGEN_RING - 1;
		z->ring[z->kopf] = '\n';
		z->voll++;
		if (i >= 0) return;                 /* steckt schon im Zustand */
	}
	augen_ring_zeile(z, zeile);
}

/* Ein write: Zeilen in buf (n Bytes, buf[n] beschreibbar, wird zerlegt); die letzte braucht kein Zeilenende.
 * Erst alles prüfen, dann übernehmen: ganz oder gar nicht. 0 = gut, -1 = zu lange Zeile oder kein Text. */
static int augen_schreiben(struct augen_zustand *z, char *buf, size_t n)
{
	size_t i, a;

	for (i = 0, a = 0; i < n; i++) {
		unsigned char c = buf[i];

		if (c == '\n') a = i + 1;
		else if ((c < 32 && c != '\t' && c != '\r') || c > 126 || i - a + 1 >= AUGEN_ZEILE) return -1;
		else if (c < 32) buf[i] = ' ';
	}
	buf[n] = '\n';
	for (i = 0, a = 0; i <= n; i++) {
		size_t e = i;

		if (buf[i] != '\n') continue;
		while (e > a && buf[e - 1] == ' ') e--;
		while (a < e && buf[a] == ' ') a++;
		buf[e] = 0;
		if (e > a) augen_zeile(z, buf + a);
		a = i + 1;
	}
	return 0;
}

static unsigned int augen_lesen(struct augen_zustand *z, char *ziel, unsigned int max)
{
	unsigned int i, n = z->voll < max ? z->voll : max;

	for (i = 0; i < n; i++) ziel[i] = z->ring[(z->kopf + i) % AUGEN_RING];
	z->kopf = (z->kopf + n) % AUGEN_RING;
	z->voll -= n;
	return n;
}

/* Leser meldet sich an: 0 = gut, -1 = es gibt schon einen */
static int augen_leser_an(struct augen_zustand *z)
{
	if (z->leser) return -1;
	z->leser = 1;
	augen_ring_neu(z);
	return 0;
}

static void augen_leser_aus(struct augen_zustand *z)
{
	z->leser = 0;
	z->kopf = z->voll = 0;
}

#endif
