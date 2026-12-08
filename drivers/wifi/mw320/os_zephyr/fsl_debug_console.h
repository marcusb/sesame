#ifndef _FSL_DEBUG_CONSOLE_H_
#define _FSL_DEBUG_CONSOLE_H_

#include <zephyr/sys/printk.h>

#ifndef PRINTF
#define PRINTF printk
#endif

#ifndef PUTCHAR
#define PUTCHAR(ch) printk("%c", (ch))
#endif

#endif /* _FSL_DEBUG_CONSOLE_H_ */
