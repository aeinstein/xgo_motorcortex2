/* Was xgo-drv den anderen Treibermodulen bereitstellt. Wer es benutzt, hängt von xgo-drv ab: modprobe lädt es mit, und
 * xgo-drv lässt sich erst danach entladen (sudo modprobe -r xgo-buttons xgo-drv). */
#ifndef XGO_API_H
#define XGO_API_H

#include <linux/proc_fs.h>

extern struct proc_dir_entry *xgo_proc_dir;     /* /proc/XGORider */

#endif
