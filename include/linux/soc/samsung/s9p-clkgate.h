/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_SOC_SAMSUNG_S9P_CLKGATE_H
#define __LINUX_SOC_SAMSUNG_S9P_CLKGATE_H

#if IS_ENABLED(CONFIG_S9P_CLKGATE)
void s9p_clkgate_replay(void);
#else
static inline void s9p_clkgate_replay(void) { }
#endif

#endif
