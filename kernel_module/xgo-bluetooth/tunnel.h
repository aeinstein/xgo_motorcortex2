/* BLE-Tunnel: Ring der empfangenen Datensätze und Zerlegen der Antwort. Eigene Datei, damit driver-test und
 * tests/test_xgo_bluetooth.py denselben Code im Userspace prüfen. Sperren setzt der Aufrufer. */
#ifndef TUNNEL_H
#define TUNNEL_H

#define TUNNEL_RING 4096
#define TUNNEL_STUECK (XGO_TUNNEL_MAX - 1)      /* Daten je Rahmen, davor 1 Byte Kennung */

struct tunnel_ring {
	u8 b[TUNNEL_RING];                      /* je Datensatz: Länge, dann Kennung + Daten */
	unsigned int kopf, belegt;
};

/* n = 1..XGO_TUNNEL_MAX. false = kein Platz, der Datensatz ist verworfen. */
static bool ring_rein(struct tunnel_ring *r, const u8 *satz, size_t n)
{
	unsigned int ziel = r->kopf + r->belegt;
	size_t i;

	if (r->belegt + n + 1 > TUNNEL_RING) return false;
	r->b[ziel % TUNNEL_RING] = n;
	for (i = 0; i < n; i++) r->b[(ziel + 1 + i) % TUNNEL_RING] = satz[i];
	r->belegt += n + 1;
	return true;
}

/* Ältesten Datensatz holen, satz fasst XGO_TUNNEL_MAX Byte. 0 = leer. */
static size_t ring_raus(struct tunnel_ring *r, u8 *satz)
{
	size_t i, n;

	if (!r->belegt) return 0;
	n = r->b[r->kopf];
	for (i = 0; i < n; i++) satz[i] = r->b[(r->kopf + 1 + i) % TUNNEL_RING];
	r->kopf = (r->kopf + n + 1) % TUNNEL_RING;
	r->belegt -= n + 1;
	return n;
}

/* Nächsten Rahmen an den Client bauen (Kennung 0 + höchstens TUNNEL_STUECK Byte): so viele Byte von daten stecken darin. */
static size_t tunnel_rahmen(const u8 *daten, size_t len, u8 *rahmen)
{
	size_t n = len < TUNNEL_STUECK ? len : TUNNEL_STUECK;

	rahmen[0] = 0;
	memcpy(rahmen + 1, daten, n);
	return n;
}

#endif
