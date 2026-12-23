/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/* Userspace interface of the Tegra124 MSENC development driver (/dev/tegra-msenc). */
#ifndef TEGRA_MSENC_UAPI_H
#define TEGRA_MSENC_UAPI_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define TEGRA_MSENC_MAX_METHODS		64
#define TEGRA_MSENC_LITERAL		0xffffffffu
#define TEGRA_MSENC_MAX_RANGES		8

struct tegra_msenc_range {
	__u32 offset;		/* work area offset */
	__u32 size;		/* bytes */
};

struct tegra_msenc_info {
	__u64 work_size;	/* bytes, mmap() offset 0 */
	__u32 work_iova;	/* device address of the work area */
	__u32 clk_rate;		/* Hz */
};

struct tegra_msenc_job {
	__u32 num_methods;
	__u32 flags;					/* must be 0 */
	__u32 method[TEGRA_MSENC_MAX_METHODS];		/* class method offset */
	__u32 value[TEGRA_MSENC_MAX_METHODS];		/* literal value */
	__u32 offset[TEGRA_MSENC_MAX_METHODS];		/* work area offset, or LITERAL */
	__s32 result;					/* out: 0 or -errno */
	__u32 hw_us;					/* out: hardware time */
	/*
	 * Cache maintenance: ranges the CPU wrote (cleaned before the job) and
	 * ranges it will read (invalidated after). Both counts 0 = whole area.
	 */
	__u32 num_to_device;
	__u32 num_from_device;
	struct tegra_msenc_range to_device[TEGRA_MSENC_MAX_RANGES];
	struct tegra_msenc_range from_device[TEGRA_MSENC_MAX_RANGES];
};

struct tegra_msenc_sync {
	__u32 offset;
	__u32 size;
	__u32 to_device;	/* 1: CPU wrote it, 0: CPU will read it */
	__u32 reserved;
};

/*
 * A page-aligned range of the work area as a dma-buf (e.g. for the GPU to
 * write an input picture straight into it). The buffer keeps its pages after
 * the device is closed; the range is the same memory the jobs address by
 * work area offset.
 */
struct tegra_msenc_export {
	__u32 offset;		/* page aligned */
	__u32 size;		/* page aligned, > 0 */
	__u32 flags;		/* O_CLOEXEC and/or O_RDWR for the fd */
	__s32 fd;		/* out */
};

#define TEGRA_MSENC_IOC_INFO	_IOR('M', 0x00, struct tegra_msenc_info)
#define TEGRA_MSENC_IOC_RUN	_IOWR('M', 0x01, struct tegra_msenc_job)
#define TEGRA_MSENC_IOC_SYNC	_IOW('M', 0x02, struct tegra_msenc_sync)
#define TEGRA_MSENC_IOC_EXPORT	_IOWR('M', 0x03, struct tegra_msenc_export)

#endif
