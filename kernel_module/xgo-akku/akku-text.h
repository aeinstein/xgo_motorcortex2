/* Antwort des ESP32 und Einstellungen <-> Text. Eigene Datei, damit tests/test_xgo_akku.py denselben Code im Userspace prüft. */
#ifndef AKKU_TEXT_H
#define AKKU_TEXT_H

/* Register 0x1d -> "mv adc_roh prozent gueltig\n", Rückgabe Länge */
static int akku_text(const u8 b[XGO_AKKU_LEN], char *buf, size_t platz)
{
	return scnprintf(buf, platz, "%u %u %u %u\n", b[0] | (b[1] << 8), b[2] | (b[3] << 8), b[4], b[5] & 1);
}

/* low_batt_level: 0..100 */
static int akku_grenze(char *text, u8 *out)
{
	u8 v;

	if (kstrtou8(strim(text), 10, &v) || v > 100) return -EINVAL;
	*out = v;
	return 0;
}

/* Herunterfahren? Unter der Grenze, nicht schon darauf; Grenze 0 heißt nie. */
static bool akku_leer(u8 prozent, u8 grenze, bool abschalten)
{
	return abschalten && prozent < grenze;
}

#endif
