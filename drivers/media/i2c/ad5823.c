// SPDX-License-Identifier: GPL-2.0-only
/*
 * Analog Devices AD5823 voice coil motor (VCM) lens driver
 *
 * The AD5823 is a 10-bit current sink with ringing compensation, controlled
 * through byte registers (unlike the AD5820/AD5821, which take a single
 * 16-bit command word). Register use, the init order and the move time
 * follow NVIDIA's GPL-2.0 ad5823.c (L4T); Xiaomi's Mi Pad 1 release of that
 * driver uses the same registers (with move time 0x5f).
 * The driver structure follows dw9714.c.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-subdev.h>

#define AD5823_REG_RESET		CCI_REG8(0x01)
#define AD5823_RESET			BIT(0)
#define AD5823_REG_MODE			CCI_REG8(0x02)
#define AD5823_MODE_ARC_RES0		0x00
#define AD5823_REG_VCM_MOVE_TIME	CCI_REG8(0x03)
#define AD5823_VCM_MOVE_TIME		0x43
/* VCM_CODE_MSB holds code bits 9:8 and the ringing control enable */
#define AD5823_REG_VCM_CODE_MSB		CCI_REG8(0x04)
#define AD5823_RING_CTRL		BIT(2)
#define AD5823_REG_VCM_CODE_LSB		CCI_REG8(0x05)

#define AD5823_MAX_FOCUS_POS		1023

struct ad5823 {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *vana;
	struct regulator *vio;
	struct gpio_desc *enable;

	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
};

static inline struct ad5823 *to_ad5823(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ad5823, sd);
}

static int ad5823_set_position(struct ad5823 *ad5823, u32 pos)
{
	int i, ret = 0;

	/*
	 * Two single-byte writes, MSB first, as the vendor driver. Retry once
	 * on -EREMOTEIO because the first write right after power-on can be
	 * NACKed before the internal VCM logic settles.
	 */
	for (i = 0; i < 2; i++) {
		ret = 0;
		cci_write(ad5823->regmap, AD5823_REG_VCM_CODE_MSB,
			  AD5823_RING_CTRL | (pos >> 8), &ret);
		cci_write(ad5823->regmap, AD5823_REG_VCM_CODE_LSB, pos & 0xff,
			  &ret);
		if (ret != -EREMOTEIO)
			break;
		usleep_range(2000, 3000);
	}

	return ret;
}

static int ad5823_init_device(struct ad5823 *ad5823)
{
	int ret = 0;

	/* as NVIDIA's driver: move time, then mode 0 */
	cci_write(ad5823->regmap, AD5823_REG_VCM_MOVE_TIME,
		  AD5823_VCM_MOVE_TIME, &ret);
	cci_write(ad5823->regmap, AD5823_REG_MODE, AD5823_MODE_ARC_RES0, &ret);

	return ret;
}

static int ad5823_power_off(struct ad5823 *ad5823)
{
	gpiod_set_value_cansleep(ad5823->enable, 0);
	regulator_disable(ad5823->vana);
	if (ad5823->vio)
		regulator_disable(ad5823->vio);

	return 0;
}

static int ad5823_power_on(struct ad5823 *ad5823)
{
	int ret;

	if (ad5823->vio) {
		ret = regulator_enable(ad5823->vio);
		if (ret)
			return ret;
	}

	ret = regulator_enable(ad5823->vana);
	if (ret)
		goto err_vio;

	gpiod_set_value_cansleep(ad5823->enable, 1);
	usleep_range(1000, 1200);

	ret = ad5823_init_device(ad5823);
	if (ret) {
		dev_err(ad5823->dev, "failed to initialise: %d\n", ret);
		goto err_off;
	}

	return 0;

err_off:
	gpiod_set_value_cansleep(ad5823->enable, 0);
	regulator_disable(ad5823->vana);
err_vio:
	if (ad5823->vio)
		regulator_disable(ad5823->vio);
	return ret;
}

static int ad5823_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	return ad5823_power_off(to_ad5823(sd));
}

static int ad5823_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ad5823 *ad5823 = to_ad5823(sd);
	int ret;

	ret = ad5823_power_on(ad5823);
	if (ret)
		return ret;

	/* restore the lens position after the reset */
	ret = ad5823_set_position(ad5823, ad5823->focus->val);
	if (ret) {
		ad5823_power_off(ad5823);
		return ret;
	}

	return 0;
}

static int ad5823_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ad5823 *ad5823 = container_of(ctrl->handler, struct ad5823,
					     ctrls);
	int ret;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	/* the position is applied on the next power up */
	if (!pm_runtime_get_if_in_use(ad5823->dev))
		return 0;

	ret = ad5823_set_position(ad5823, ctrl->val);

	pm_runtime_put(ad5823->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ad5823_ctrl_ops = {
	.s_ctrl = ad5823_set_ctrl,
};

static int ad5823_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int ad5823_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops ad5823_internal_ops = {
	.open = ad5823_open,
	.close = ad5823_close,
};

static const struct v4l2_subdev_core_ops ad5823_core_ops = {
	.log_status = v4l2_ctrl_subdev_log_status,
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_ops ad5823_ops = {
	.core = &ad5823_core_ops,
};

static int ad5823_init_controls(struct ad5823 *ad5823)
{
	struct v4l2_ctrl_handler *hdl = &ad5823->ctrls;

	v4l2_ctrl_handler_init(hdl, 1);

	/* 0 = no coil current: lens at rest (beyond infinity) */
	ad5823->focus = v4l2_ctrl_new_std(hdl, &ad5823_ctrl_ops,
					  V4L2_CID_FOCUS_ABSOLUTE, 0,
					  AD5823_MAX_FOCUS_POS, 1, 0);

	if (hdl->error) {
		int ret = hdl->error;

		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	ad5823->sd.ctrl_handler = hdl;

	return 0;
}

static int ad5823_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ad5823 *ad5823;
	bool powered;
	int ret;

	ad5823 = devm_kzalloc(dev, sizeof(*ad5823), GFP_KERNEL);
	if (!ad5823)
		return -ENOMEM;

	ad5823->dev = dev;

	ad5823->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(ad5823->regmap))
		return PTR_ERR(ad5823->regmap);

	ad5823->vana = devm_regulator_get(dev, "VANA");
	if (IS_ERR(ad5823->vana))
		return dev_err_probe(dev, PTR_ERR(ad5823->vana),
				     "failed to get the VANA supply\n");

	/* the I2C pull-ups may sit on the camera I/O rail */
	ad5823->vio = devm_regulator_get_optional(dev, "vio");
	if (IS_ERR(ad5823->vio)) {
		if (PTR_ERR(ad5823->vio) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ad5823->vio),
					     "failed to get the vio supply\n");
		ad5823->vio = NULL;
	}

	ad5823->enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(ad5823->enable))
		return dev_err_probe(dev, PTR_ERR(ad5823->enable),
				     "failed to get the enable GPIO\n");

	v4l2_i2c_subdev_init(&ad5823->sd, client, &ad5823_ops);
	ad5823->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	ad5823->sd.internal_ops = &ad5823_internal_ops;
	ad5823->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = ad5823_init_controls(ad5823);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add controls\n");

	ret = media_entity_pads_init(&ad5823->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrls;

	/*
	 * Check that the device answers, but do not fail the probe: the image
	 * sensor waits for its lens-focus subdev, so a missing lens would
	 * otherwise also take the camera down.
	 */
	powered = !ad5823_power_on(ad5823);
	if (powered) {
		pm_runtime_set_active(dev);
		pm_runtime_get_noresume(dev);
	} else {
		dev_warn(dev, "no answer at probe, check the supplies\n");
	}
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&ad5823->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_pm;
	}

	if (powered)
		pm_runtime_put(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	if (powered) {
		pm_runtime_set_suspended(dev);
		pm_runtime_put_noidle(dev);
		ad5823_power_off(ad5823);
	}
	media_entity_cleanup(&ad5823->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&ad5823->ctrls);
	return ret;
}

static void ad5823_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ad5823 *ad5823 = to_ad5823(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&ad5823->ctrls);
	media_entity_cleanup(&sd->entity);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		ad5823_power_off(ad5823);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ad5823_pm_ops, ad5823_runtime_suspend,
				 ad5823_runtime_resume, NULL);

static const struct of_device_id ad5823_of_match[] = {
	{ .compatible = "adi,ad5823" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ad5823_of_match);

static struct i2c_driver ad5823_i2c_driver = {
	.driver = {
		.name = "ad5823",
		.of_match_table = ad5823_of_match,
		.pm = pm_ptr(&ad5823_pm_ops),
	},
	.probe = ad5823_probe,
	.remove = ad5823_remove,
};
module_i2c_driver(ad5823_i2c_driver);

MODULE_DESCRIPTION("Analog Devices AD5823 VCM lens driver");
MODULE_LICENSE("GPL");
