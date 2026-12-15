// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sync point helpers for tegra-video on the grate host1x driver.
 *
 * The VI increments its sync points from hardware conditions (frame start,
 * memory write ack) and the driver only needs "next threshold" bookkeeping
 * and a wait. The expected maximum is kept here per sync point id; waits
 * poll the counter (one capture is in flight at a time, so this is cheap).
 *
 * The maximum is a full 32-bit counter value, so it is kept in a plain
 * array: an xarray value entry only holds BITS_PER_LONG - 1 bits and
 * warns once a counter (or its reset value) has bit 31 set.
 */
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/spinlock.h>

#include "host1x-compat.h"

/* Tegra20..Tegra124 have at most 192 sync points */
#define TEGRA_VIDEO_MAX_SYNCPTS	256

static DEFINE_SPINLOCK(tegra_video_syncpt_lock);
static u32 tegra_video_syncpt_max[TEGRA_VIDEO_MAX_SYNCPTS];

static bool tegra_video_syncpt_expired(u32 value, u32 thresh)
{
	return (s32)(value - thresh) >= 0;
}

struct host1x_syncpt *tegra_video_syncpt_request(struct host1x_client *client,
						 unsigned long flags)
{
	struct host1x *host;
	struct host1x_syncpt *sp;

	if (!client->host || !client->host->parent)
		return NULL;

	host = dev_get_drvdata(client->host->parent);
	if (!host)
		return NULL;

	sp = (host1x_syncpt_request)(host);	/* grate API, not the macro */
	if (IS_ERR_OR_NULL(sp))
		return NULL;

	if (WARN_ON(sp->id >= TEGRA_VIDEO_MAX_SYNCPTS)) {
		host1x_syncpt_put(sp);
		return NULL;
	}

	host1x_syncpt_associate_device(sp, client->dev);

	/* the hardware counter starts where the last user left it */
	spin_lock(&tegra_video_syncpt_lock);
	tegra_video_syncpt_max[sp->id] = host1x_syncpt_read(sp);
	spin_unlock(&tegra_video_syncpt_lock);

	return sp;
}

u32 tegra_video_syncpt_incr_max(struct host1x_syncpt *sp, u32 incrs)
{
	u32 max;

	spin_lock(&tegra_video_syncpt_lock);
	max = tegra_video_syncpt_max[sp->id] += incrs;
	spin_unlock(&tegra_video_syncpt_lock);

	return max;
}

/*
 * grate has no CPU increment. tegra-video only uses it to account for a
 * hardware event that did not happen (capture timeout), so take the
 * expected value back by one instead.
 */
int tegra_video_syncpt_incr(struct host1x_syncpt *sp)
{
	spin_lock(&tegra_video_syncpt_lock);
	tegra_video_syncpt_max[sp->id]--;
	spin_unlock(&tegra_video_syncpt_lock);

	return 0;
}

int tegra_video_syncpt_wait(struct host1x_syncpt *sp, u32 thresh,
			    long timeout, u32 *value)
{
	u32 val;
	int ret;

	ret = read_poll_timeout(host1x_syncpt_read, val,
				tegra_video_syncpt_expired(val, thresh),
				200, jiffies_to_usecs(timeout), false, sp);
	if (value)
		*value = val;

	return ret ? -EAGAIN : 0;
}
