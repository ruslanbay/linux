/* SPDX-License-Identifier: GPL-2.0-only */
/* Galaxy S9 DP link: what the DECON2 CRTC needs around its own start/stop */
#ifndef __S9P_DP_H
#define __S9P_DP_H

struct drm_bridge;
struct drm_display_mode;

/* link up, trained, @mode's timing in the DP timing generator, LH channel on */
int s9dp_stream_on(struct drm_bridge *bridge, const struct drm_display_mode *mode);
/* everything off again; call once DECON2 is idle */
void s9dp_stream_off(struct drm_bridge *bridge);

#endif
