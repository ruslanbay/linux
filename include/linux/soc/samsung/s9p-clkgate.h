/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_SOC_SAMSUNG_S9P_CLKGATE_H
#define __LINUX_SOC_SAMSUNG_S9P_CLKGATE_H

#include <linux/kconfig.h>

#if IS_ENABLED(CONFIG_S9P_CLKGATE)
unsigned int s9p_clkgate_replay(void);
#else
static inline unsigned int s9p_clkgate_replay(void) { return 0; }
#endif

#endif
