/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * host1x API used by tegra-video, on top of either the upstream host1x
 * driver or the grate host1x driver (CONFIG_GRATE_HOST1X).
 *
 * The grate driver has the same bus/client API but a smaller sync point API:
 * no client-managed flag, no software "max" value, no CPU increment and no
 * blocking wait. The few calls tegra-video needs are provided here.
 */
#ifndef __TEGRA_VIDEO_HOST1X_COMPAT_H__
#define __TEGRA_VIDEO_HOST1X_COMPAT_H__

#if IS_ENABLED(CONFIG_GRATE_HOST1X)

#include <linux/host1x-grate.h>

#define HOST1X_SYNCPT_CLIENT_MANAGED	BIT(0)

struct host1x_syncpt *tegra_video_syncpt_request(struct host1x_client *client,
						 unsigned long flags);
u32 tegra_video_syncpt_incr_max(struct host1x_syncpt *sp, u32 incrs);
int tegra_video_syncpt_incr(struct host1x_syncpt *sp);
int tegra_video_syncpt_wait(struct host1x_syncpt *sp, u32 thresh,
			    long timeout, u32 *value);

static inline u32 host1x_syncpt_id(struct host1x_syncpt *sp)
{
	return sp->id;
}

/* grate's own host1x_syncpt_request() takes the host1x instance */
#define host1x_syncpt_request(client, flags) \
	tegra_video_syncpt_request(client, flags)
#define host1x_syncpt_incr_max(sp, incrs)	tegra_video_syncpt_incr_max(sp, incrs)
#define host1x_syncpt_incr(sp)			tegra_video_syncpt_incr(sp)
#define host1x_syncpt_wait(sp, thresh, timeout, value) \
	tegra_video_syncpt_wait(sp, thresh, timeout, value)

#else

#include "host1x-compat.h"

#endif

#endif /* __TEGRA_VIDEO_HOST1X_COMPAT_H__ */
