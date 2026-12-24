/* Was xgo-drv den anderen Treibermodulen bereitstellt: die Verbindung zum ESP32 und die Verzeichnisse. Wer etwas davon
 * benutzt, hängt von xgo-drv ab: modprobe lädt es mit, und xgo-drv lässt sich erst nach diesen Modulen entladen
 * (sudo modprobe -r xgo-buttons xgo-leds xgo-akku xgo-bluetooth xgo-drv). */
#ifndef XGO_API_H
#define XGO_API_H

#include <linux/proc_fs.h>
#include <linux/types.h>

extern struct proc_dir_entry *xgo_proc_dir;             /* /proc/XGORider */
extern struct proc_dir_entry *xgo_proc_settings;        /* /proc/XGORider/settings */

/* Register des ESP32 schreiben (Nummern: constants.h). Kann schlafen, der ESP32 bestätigt nichts.
 * 0 oder negativer Fehler, -ESHUTDOWN sobald der Pi herunterfährt. */
int xgo_write(u8 reg, const void *daten, size_t len);

/* Register des ESP32 lesen, genau len Byte. Schläft, bis die Antwort da ist, höchstens timeout_ms nach dem eigenen
 * Senden; davor wartet es, bis eine laufende Anfrage fertig ist (es ist immer nur eine offen).
 * 0 oder negativer Fehler, dann ist daten unverändert: -ETIMEDOUT = keine Antwort (Firmware kennt das Register nicht). */
int xgo_read(u8 reg, void *daten, size_t len, unsigned int timeout_ms);

/* Empfänger der Tunnelrahmen vom BLE-Client (Firmware-Patch 01-ble): satz = Kennung + Daten, n = 1..XGO_TUNNEL_MAX.
 * f läuft im Lese-Thread der seriellen Schnittstelle: kurz bleiben, nie xgo_read aufrufen (die Antwort käme nie an).
 * Einer zur Zeit, sonst -EBUSY. NULL meldet ab; danach läuft f nicht mehr. */
int xgo_tunnel_empfang(void (*f)(const u8 *satz, size_t n));

#endif
