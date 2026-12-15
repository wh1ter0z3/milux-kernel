// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sync point helpers for tegra-video on the grate host1x driver.
 *
 * The VI increments its sync points from hardware conditions (frame start,
 * memory write ack) and the driver only needs "next threshold" bookkeeping
 * and a wait. The expected maximum is kept here per sync point id; waits
 * poll the counter (one capture is in flight at a time, so this is cheap).
 */
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/xarray.h>

#include "host1x-compat.h"

static DEFINE_XARRAY(tegra_video_syncpt_max);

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

	host1x_syncpt_associate_device(sp, client->dev);

	/* the hardware counter starts where the last user left it */
	if (xa_err(xa_store(&tegra_video_syncpt_max, sp->id,
			    xa_mk_value(host1x_syncpt_read(sp)), GFP_KERNEL))) {
		host1x_syncpt_put(sp);
		return NULL;
	}

	return sp;
}

u32 tegra_video_syncpt_incr_max(struct host1x_syncpt *sp, u32 incrs)
{
	u32 max;

	xa_lock(&tegra_video_syncpt_max);
	max = xa_to_value(xa_load(&tegra_video_syncpt_max, sp->id)) + incrs;
	__xa_store(&tegra_video_syncpt_max, sp->id, xa_mk_value(max), GFP_ATOMIC);
	xa_unlock(&tegra_video_syncpt_max);

	return max;
}

/*
 * grate has no CPU increment. tegra-video only uses it to account for a
 * hardware event that did not happen (capture timeout), so take the
 * expected value back by one instead.
 */
int tegra_video_syncpt_incr(struct host1x_syncpt *sp)
{
	u32 max;

	xa_lock(&tegra_video_syncpt_max);
	max = xa_to_value(xa_load(&tegra_video_syncpt_max, sp->id)) - 1;
	__xa_store(&tegra_video_syncpt_max, sp->id, xa_mk_value(max), GFP_ATOMIC);
	xa_unlock(&tegra_video_syncpt_max);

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
