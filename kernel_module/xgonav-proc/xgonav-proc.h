/* Kernelmodul xgonav-proc: ein Verzeichnis /proc/xgonav, je Thema eine Quelldatei mit init/exit. */
#ifndef XGONAV_PROC_H
#define XGONAV_PROC_H

#include <linux/proc_fs.h>

int augen_init(struct proc_dir_entry *dir);
/* Wartende Leser wecken; danach entfernt main.c die Einträge (proc_remove wartet auf laufende Aufrufe). */
void augen_schliessen(void);

#endif
