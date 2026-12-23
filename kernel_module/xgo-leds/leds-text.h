/* Text -> Bytes für den ESP32. Eigene Datei, damit tests/test_xgo_leds.py denselben Code im Userspace prüft. */
#ifndef LEDS_TEXT_H
#define LEDS_TEXT_H

/* "#RRGGBB" oder "#RRGGBB\n" -> 3 Byte. text ist nullterminiert, len ohne die Null. */
static int leds_farbe(const char *text, size_t len, u8 rgb[3])
{
	int i;

	if (len < 7 || len > 8 || text[0] != '#') return -EINVAL;
	for (i = 1; i < 7; i++)
		if (!isxdigit(text[i])) return -EINVAL;
	return sscanf(text + 1, "%2hhx%2hhx%2hhx", &rgb[0], &rgb[1], &rgb[2]) == 3 ? 0 : -EINVAL;
}

/* "effekt r g b periode wdh maske" (genau 7 Zahlen 0..255) -> 7 Byte. text wird dabei zerlegt. */
static int leds_effekt(char *text, u8 out[XGO_LED_EFFEKT_LEN])
{
	char *p = strim(text), *t;
	int n = 0;

	while ((t = strsep(&p, " \t")) != NULL) {
		if (!*t) continue;
		if (n >= XGO_LED_EFFEKT_LEN || kstrtou8(t, 0, &out[n])) return -EINVAL;
		n++;
	}
	return n == XGO_LED_EFFEKT_LEN ? 0 : -EINVAL;
}

#endif
