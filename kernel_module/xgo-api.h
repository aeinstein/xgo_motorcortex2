/* Was xgo-drv den anderen Treibermodulen bereitstellt: die Verbindung zum ESP32 und die Verzeichnisse. Wer etwas davon
 * benutzt, hängt von xgo-drv ab: modprobe lädt es mit, und xgo-drv lässt sich erst nach diesen Modulen entladen
 * (sudo modprobe -r xgo-buttons xgo-leds xgo-drv). */
#ifndef XGO_API_H
#define XGO_API_H

#include <linux/proc_fs.h>
#include <linux/types.h>

extern struct proc_dir_entry *xgo_proc_dir;             /* /proc/XGORider */
extern struct proc_dir_entry *xgo_proc_settings;        /* /proc/XGORider/settings */

/* Register des ESP32 schreiben (Nummern: constants.h). Kann schlafen, der ESP32 bestätigt nichts.
 * 0 oder negativer Fehler, -ESHUTDOWN sobald der Pi herunterfährt. */
int xgo_write(u8 reg, const void *daten, size_t len);

#endif
