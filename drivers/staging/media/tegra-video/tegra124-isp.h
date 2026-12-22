/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Tegra124 camera ISP (ISP-A/ISP-B) used inline behind the VI.
 */
#ifndef __TEGRA124_ISP_H__
#define __TEGRA124_ISP_H__

#include <linux/types.h>

struct device;
struct device_node;
struct platform_driver;
struct tegra_isp;

/* output surface layout inside one capture buffer */
struct tegra_isp_layout {
	u32 stride_y;
	u32 stride_uv;
	u32 offset_u;
	u32 offset_v;
	u32 size;
};

/*
 * The VI side of one ISP frame: the VI_CSI_n registers the ISP job writes by
 * host1x method before it fires the channel's single shot.
 */
struct tegra_isp_vi_shot {
	u32 csi_base;		/* VI_CSI_n byte offset in the VI aperture */
	u32 image_def;
	u32 rgb2y;
	u32 image_size;
	u32 word_count;
	u32 data_type;
	u32 fs_cond;		/* VI frame start condition of the channel */
	u32 fe_cond;		/* VI frame end condition (diagnostics only) */
	/*
	 * If set, the sync point arms and the single shot are written by the
	 * CPU (MMIO) once the ISP has taken its job; the routing words still
	 * go by host1x method.
	 */
	int (*mmio_shot)(void *priv, const u32 *arms, unsigned int narms);
	/* optional: called right before a job with a shot is submitted */
	void (*prepare)(void *priv);
	/* optional: log the VI/CSI state (diagnostics) */
	void (*dump)(void *priv, const char *what);
	void *priv;
};

#if IS_ENABLED(CONFIG_GRATE_HOST1X) && defined(CONFIG_ARCH_TEGRA_124_SOC)
extern struct platform_driver tegra124_isp_driver;

struct tegra_isp *tegra124_isp_get(struct device_node *np);
void tegra124_isp_put(struct tegra_isp *isp);
struct device *tegra124_isp_dev(struct tegra_isp *isp);
u32 tegra124_isp_vi_dest(struct tegra_isp *isp);
unsigned long tegra124_isp_clk_rate(struct tegra_isp *isp);
bool tegra124_isp_on_pllc4(struct tegra_isp *isp);
void tegra124_isp_layout(unsigned int width, unsigned int height,
			 struct tegra_isp_layout *lay);
unsigned long tegra124_isp_pllc4_rate(void);
int tegra124_isp_open(struct tegra_isp *isp, unsigned int width,
		      unsigned int height, unsigned long pllc4_hz,
		      const struct tegra_isp_vi_shot *shot);
int tegra124_isp_warmup(struct tegra_isp *isp,
			const struct tegra_isp_vi_shot *shot);
int tegra124_isp_frame(struct tegra_isp *isp, dma_addr_t addr,
		       const struct tegra_isp_vi_shot *shot);
bool tegra124_isp_can_pipeline(struct tegra_isp *isp,
			       const struct tegra_isp_vi_shot *shot);
int tegra124_isp_frame_queue(struct tegra_isp *isp, dma_addr_t addr,
			     const struct tegra_isp_vi_shot *shot);
bool tegra124_isp_frame_ready(struct tegra_isp *isp);
int tegra124_isp_frame_complete(struct tegra_isp *isp);
void tegra124_isp_close(struct tegra_isp *isp);
void tegra124_isp_set_wb(struct tegra_isp *isp, u32 r, u32 b);
void tegra124_isp_set_sensor(struct tegra_isp *isp, const char *name);
void tegra124_isp_get_wb(struct tegra_isp *isp, u32 *r, u32 *b);
const u16 *tegra124_isp_lin(struct tegra_isp *isp);
void tegra124_isp_ccm_inv(struct tegra_isp *isp, s32 inv[9]);
void tegra124_isp_awb_settled(struct tegra_isp *isp, u32 r, u32 b);
unsigned int tegra124_isp_saturation(struct tegra_isp *isp);
u32 tegra124_isp_px_offset(const struct tegra_isp_layout *lay,
			   unsigned int plane, unsigned int x, unsigned int y);
#else
#include <linux/err.h>
static inline struct tegra_isp *tegra124_isp_get(struct device_node *np)
{
	return ERR_PTR(-ENODEV);
}
static inline void tegra124_isp_put(struct tegra_isp *isp) { }
static inline struct device *tegra124_isp_dev(struct tegra_isp *isp)
{
	return NULL;
}
static inline u32 tegra124_isp_vi_dest(struct tegra_isp *isp) { return 0; }
static inline bool tegra124_isp_on_pllc4(struct tegra_isp *isp) { return false; }
static inline unsigned long tegra124_isp_clk_rate(struct tegra_isp *isp)
{
	return 0;
}
static inline void tegra124_isp_layout(unsigned int width, unsigned int height,
				       struct tegra_isp_layout *lay) { }
static inline unsigned long tegra124_isp_pllc4_rate(void)
{
	return 0;
}
static inline int tegra124_isp_open(struct tegra_isp *isp, unsigned int width,
				    unsigned int height, unsigned long pllc4_hz,
				    const struct tegra_isp_vi_shot *shot)
{
	return -ENODEV;
}
static inline int tegra124_isp_warmup(struct tegra_isp *isp,
				      const struct tegra_isp_vi_shot *shot)
{
	return -ENODEV;
}
static inline int tegra124_isp_frame(struct tegra_isp *isp, dma_addr_t addr,
				     const struct tegra_isp_vi_shot *shot)
{
	return -ENODEV;
}
static inline bool tegra124_isp_can_pipeline(struct tegra_isp *isp,
					     const struct tegra_isp_vi_shot *shot)
{
	return false;
}
static inline int tegra124_isp_frame_queue(struct tegra_isp *isp, dma_addr_t addr,
					   const struct tegra_isp_vi_shot *shot)
{
	return -ENODEV;
}
static inline bool tegra124_isp_frame_ready(struct tegra_isp *isp) { return false; }
static inline int tegra124_isp_frame_complete(struct tegra_isp *isp)
{
	return -ENODEV;
}
static inline void tegra124_isp_close(struct tegra_isp *isp) { }
static inline void tegra124_isp_set_wb(struct tegra_isp *isp, u32 r, u32 b) { }
static inline void tegra124_isp_set_sensor(struct tegra_isp *isp, const char *name) { }
static inline void tegra124_isp_get_wb(struct tegra_isp *isp, u32 *r, u32 *b)
{
	*r = *b = 0;
}
static inline const u16 *tegra124_isp_lin(struct tegra_isp *isp)
{
	return NULL;
}
static inline void tegra124_isp_awb_settled(struct tegra_isp *isp, u32 r, u32 b) { }
static inline void tegra124_isp_ccm_inv(struct tegra_isp *isp, s32 inv[9])
{
	memset(inv, 0, 9 * sizeof(*inv));
	inv[0] = inv[4] = inv[8] = 4096;
}
static inline unsigned int tegra124_isp_saturation(struct tegra_isp *isp)
{
	return 100;
}
static inline u32 tegra124_isp_px_offset(const struct tegra_isp_layout *lay,
					 unsigned int plane, unsigned int x,
					 unsigned int y)
{
	return 0;
}
#endif

#endif
