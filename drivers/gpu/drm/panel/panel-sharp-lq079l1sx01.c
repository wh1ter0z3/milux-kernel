// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016 XiaoMi, Inc.
 * Copyright (c) 2024 Svyatoslav Ryhel <clamor95@gmail.com>
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

/*
 * Power-up order of the Sharp LCY-W13Z51 specification (LQ079L1SX01),
 * table 15: logic supply (IOVCC; avdd and vddio on this board), 10 ms,
 * VSP, 10 ms, VSN, 20 ms, then reset. Power-down (table 17) runs the
 * same list backwards with 10 ms between the bias rails and the logic
 * supply. The order matters: the driver ICs must run their logic,
 * including the polarity alternation, before the LCD bias appears, or
 * the liquid crystal sees a DC charge (specification, "Other Notice"
 * 4). regulator_bulk_enable() switches the rails on in parallel, in no
 * particular order.
 */
static const struct regulator_bulk_data sharp_supplies[] = {
	{ .supply = "avdd" }, { .supply = "vddio" },
	{ .supply = "vsp" }, { .supply = "vsn" },
};

/* wait after switching supply i on */
static const unsigned int sharp_supply_on_ms[] = { 0, 10, 10, 20 };
/* wait before switching supply i off */
static const unsigned int sharp_supply_off_ms[] = { 0, 10, 10, 10 };

/*
 * The bias rails are plain GPIO switches without active discharge. Give
 * them some time to bleed off before the next power-up so that every
 * screen-on starts from a powered-down panel, as the sequence assumes.
 */
#define SHARP_MIN_OFF_MS	200

struct sharp_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi[2];

	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;

	const struct drm_display_mode *mode;

	ktime_t off_time;
};

static inline struct sharp_panel *to_sharp_panel(struct drm_panel *panel)
{
	return container_of(panel, struct sharp_panel, panel);
}

/* Switch off the first @count supplies, last one first; reset stays asserted. */
static int sharp_panel_power_off(struct sharp_panel *sharp, unsigned int count)
{
	int err, ret = 0;

	gpiod_set_value_cansleep(sharp->reset_gpio, 1);

	while (count--) {
		if (sharp_supply_off_ms[count])
			msleep(sharp_supply_off_ms[count]);

		err = regulator_disable(sharp->supplies[count].consumer);
		if (err && !ret)
			ret = err;
	}

	sharp->off_time = ktime_get();

	return ret;
}

static int sharp_panel_power_on(struct sharp_panel *sharp)
{
	s64 off_ms;
	unsigned int i;
	int ret;

	if (sharp->off_time) {
		off_ms = ktime_ms_delta(ktime_get(), sharp->off_time);
		if (off_ms >= 0 && off_ms < SHARP_MIN_OFF_MS)
			msleep(SHARP_MIN_OFF_MS - off_ms);
	}

	/* reset low while the supplies come up (tRW1 >= 15 ms, table 14) */
	gpiod_set_value_cansleep(sharp->reset_gpio, 1);

	for (i = 0; i < ARRAY_SIZE(sharp_supplies); i++) {
		ret = regulator_enable(sharp->supplies[i].consumer);
		if (ret) {
			sharp_panel_power_off(sharp, i);
			return ret;
		}

		if (sharp_supply_on_ms[i])
			msleep(sharp_supply_on_ms[i]);
	}

	/* table 15: release, 10 ms, reset, 10 ms, release, 30 ms */
	if (sharp->reset_gpio) {
		gpiod_set_value_cansleep(sharp->reset_gpio, 0);
		usleep_range(10000, 11000);
		gpiod_set_value_cansleep(sharp->reset_gpio, 1);
		usleep_range(10000, 11000);
		gpiod_set_value_cansleep(sharp->reset_gpio, 0);
	}

	msleep(30);

	return 0;
}

static int sharp_panel_prepare(struct drm_panel *panel)
{
	struct sharp_panel *sharp = to_sharp_panel(panel);
	struct device *dev = panel->dev;
	struct mipi_dsi_device *dsi0 = sharp->dsi[0];
	struct mipi_dsi_device *dsi1 = sharp->dsi[1];
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = NULL };
	int ret;

	ret = sharp_panel_power_on(sharp);
	if (ret) {
		dev_err(dev, "error enabling regulators (%d)\n", ret);
		return ret;
	}

	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, MIPI_DCS_EXIT_SLEEP_MODE);
	mipi_dsi_msleep(&dsi_ctx, 120);

	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0xff);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_WRITE_POWER_SAVE, 0x01);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x2c);

	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, MIPI_DCS_SET_DISPLAY_ON);
	if (dsi_ctx.accum_err)
		dev_warn(dev, "panel initialization failed: %d\n", dsi_ctx.accum_err);

	/* table 15: at least 120 ms after DISPLAY_ON before the first image */
	msleep(120);

	return 0;
}

static int sharp_panel_unprepare(struct drm_panel *panel)
{
	struct sharp_panel *sharp = to_sharp_panel(panel);
	struct mipi_dsi_device *dsi0 = sharp->dsi[0];
	struct mipi_dsi_device *dsi1 = sharp->dsi[1];
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = NULL };

	/* table 17: backlight control off, display off, sleep in */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x00);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, MIPI_DCS_SET_DISPLAY_OFF);
	mipi_dsi_msleep(&dsi_ctx, 100);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, MIPI_DCS_ENTER_SLEEP_MODE);
	mipi_dsi_msleep(&dsi_ctx, 150);

	/*
	 * Remove the supplies even if a command failed: the next prepare
	 * starts the panel from scratch anyway.
	 */
	return sharp_panel_power_off(sharp, ARRAY_SIZE(sharp_supplies));
}

static const struct drm_display_mode default_mode = {
	.clock = (1536 + 136 + 28 + 28) * (2048 + 14 + 8 + 2) * 60 / 1000,
	.hdisplay = 1536,
	.hsync_start = 1536 + 136,
	.hsync_end = 1536 + 136 + 28,
	.htotal = 1536 + 136 + 28 + 28,
	.vdisplay = 2048,
	.vsync_start = 2048 + 14,
	.vsync_end = 2048 + 14 + 8,
	.vtotal = 2048 + 14 + 8 + 2,
	.width_mm = 120,
	.height_mm = 160,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

/*
 * Half rate (30 Hz) for static content such as reading: the pixel clock,
 * the line and the active area stay those of the 60 Hz mode; only the
 * vertical front porch grows by one frame's worth of lines (14 + 2072),
 * so every frame lasts two. The DSI link rate does not change, the
 * display controller fetches the framebuffer half as often.
 * Reference: Artem Bambalov's (arttttt) mocha kernel (stretched front
 * porch for an idle refresh rate).
 */
static const struct drm_display_mode half_rate_mode = {
	.clock = (1536 + 136 + 28 + 28) * (2048 + 14 + 8 + 2) * 60 / 1000,
	.hdisplay = 1536,
	.hsync_start = 1536 + 136,
	.hsync_end = 1536 + 136 + 28,
	.htotal = 1536 + 136 + 28 + 28,
	.vdisplay = 2048,
	.vsync_start = 2048 + 14 + 2072,
	.vsync_end = 2048 + 14 + 2072 + 8,
	.vtotal = 2048 + 14 + 2072 + 8 + 2,
	.width_mm = 120,
	.height_mm = 160,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int sharp_panel_get_modes(struct drm_panel *panel,
				 struct drm_connector *connector)
{
	struct drm_display_mode *mode;
	int count;

	count = drm_connector_helper_get_modes_fixed(connector, &default_mode);

	mode = drm_mode_duplicate(connector->dev, &half_rate_mode);
	if (!mode)
		return count;

	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);

	return count + 1;
}

static const struct drm_panel_funcs sharp_panel_funcs = {
	.unprepare = sharp_panel_unprepare,
	.prepare = sharp_panel_prepare,
	.get_modes = sharp_panel_get_modes,
};

static int sharp_panel_probe(struct mipi_dsi_device *dsi)
{
	const struct mipi_dsi_device_info info = { "sharp-link1", 0, NULL };
	struct device *dev = &dsi->dev;
	struct device_node *dsi_r;
	struct mipi_dsi_host *dsi_r_host;
	struct sharp_panel *sharp;
	int i, ret;

	sharp = devm_drm_panel_alloc(dev, struct sharp_panel, panel,
				     &sharp_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(sharp))
		return PTR_ERR(sharp);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(sharp_supplies),
					    sharp_supplies, &sharp->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sharp->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(sharp->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sharp->reset_gpio),
				     "failed to get reset GPIO\n");

	/* Panel is always connected to two DSI hosts, DSI0 is left, DSI1 is right */
	dsi_r = of_graph_get_remote_node(dsi->dev.of_node, 1, -1);
	if (!dsi_r)
		return dev_err_probe(dev, -ENODEV, "failed to find second DSI host node\n");

	dsi_r_host = of_find_mipi_dsi_host_by_node(dsi_r);
	of_node_put(dsi_r);
	if (!dsi_r_host)
		return dev_err_probe(dev, -EPROBE_DEFER, "cannot get secondary DSI host\n");

	sharp->dsi[1] = devm_mipi_dsi_device_register_full(dev, dsi_r_host, &info);
	if (IS_ERR(sharp->dsi[1]))
		return dev_err_probe(dev, PTR_ERR(sharp->dsi[1]),
				     "second link registration failed\n");

	sharp->dsi[0] = dsi;
	mipi_dsi_set_drvdata(dsi, sharp);

	ret = drm_panel_of_backlight(&sharp->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	drm_panel_add(&sharp->panel);

	for (i = 0; i < ARRAY_SIZE(sharp->dsi); i++) {
		if (!sharp->dsi[i])
			continue;

		sharp->dsi[i]->lanes = 4;
		sharp->dsi[i]->format = MIPI_DSI_FMT_RGB888;
		sharp->dsi[i]->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_LPM;

		ret = devm_mipi_dsi_attach(dev, sharp->dsi[i]);
		if (ret < 0) {
			drm_panel_remove(&sharp->panel);
			return dev_err_probe(dev, ret, "failed to attach to DSI%d\n", i);
		}
	}

	return 0;
}

static void sharp_panel_remove(struct mipi_dsi_device *dsi)
{
	struct sharp_panel *sharp = mipi_dsi_get_drvdata(dsi);

	drm_panel_remove(&sharp->panel);
}

static const struct of_device_id sharp_of_match[] = {
	{ .compatible = "sharp,lq079l1sx01" },
	{ }
};
MODULE_DEVICE_TABLE(of, sharp_of_match);

static struct mipi_dsi_driver sharp_panel_driver = {
	.driver = {
		.name = "panel-sharp-lq079l1sx01",
		.of_match_table = sharp_of_match,
	},
	.probe = sharp_panel_probe,
	.remove = sharp_panel_remove,
};
module_mipi_dsi_driver(sharp_panel_driver);

MODULE_AUTHOR("Svyatoslav Ryhel <clamor95@gmail.com>");
MODULE_DESCRIPTION("Sharp LQ079L1SX01 panel driver");
MODULE_LICENSE("GPL");
