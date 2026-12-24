/* Was xgonav-proc den anderen Modulen bereitstellt: das Verzeichnis. Wer es benutzt, wird vor xgonav-proc entladen. */
#ifndef XGONAV_API_H
#define XGONAV_API_H

#include <linux/proc_fs.h>

extern struct proc_dir_entry *xgonav_proc_dir;          /* /proc/xgonav */

#endif
