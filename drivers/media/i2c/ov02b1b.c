// SPDX-License-Identifier: GPL-2.0
/*
 * OmniVision OV02B1B 2MP depth CMOS image sensor driver.
 *
 * sweet_k6a Sunny CamX (sweet_sunny_ov02b1b.bin): 1600x1200 1-lane D-PHY,
 * MCLK 19.2 MHz, VTS 1238, HTS 1792, pixel rate 66.56 MHz, CHIP_ID 0x002B
 * at 0x02 (live CCI1 0x3c). Page register 0xfd. No CSIPHY3 OF link — gc02m1
 * owns PHY3; GPIO88 mux (output-high = macro) is I2C-only CHIP_ID this round.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define OV02B1B_REG_PAGE		CCI_REG8(0xfd)
#define OV02B1B_REG_CHIP_ID		CCI_REG16(0x02)
#define OV02B1B_CHIP_ID			0x002b

#define OV02B1B_REG_EXPOSURE		CCI_REG16(0x14)
#define OV02B1B_REG_AGAIN		CCI_REG8(0x03)
#define OV02B1B_REG_STREAM		CCI_REG8(0xc2)
#define OV02B1B_STREAM_ON		0x01
#define OV02B1B_STREAM_OFF		0x00

#define OV02B1B_XCLK_FREQ		19200000
#define OV02B1B_LINK_FREQ		332800000LL
#define OV02B1B_PIXEL_RATE		66560000ULL

#define OV02B1B_WIDTH			1600
#define OV02B1B_HEIGHT			1200
#define OV02B1B_HTS			1792
#define OV02B1B_VTS_DEF			1238
#define OV02B1B_VTS_MAX			0x0fff
#define OV02B1B_EXPOSURE_MIN		4
#define OV02B1B_EXPOSURE_MARGIN		4

#define OV02B1B_GAIN_MIN		0x10
#define OV02B1B_GAIN_MAX		0xf8
#define OV02B1B_GAIN_DEFAULT		0x70

static const char * const ov02b1b_supply_names[] = {
	"avdd",
	"dovdd",
};

static const s64 ov02b1b_link_freqs[] = {
	OV02B1B_LINK_FREQ,
};

static const struct cci_reg_sequence ov02b1b_init_regs[] = {
	{ CCI_REG8(0xfd), 0x00 }, { CCI_REG8(0x24), 0x03 }, { CCI_REG8(0x25), 0x0c }, { CCI_REG8(0x29), 0x02 },
	{ CCI_REG8(0x2a), 0x31 }, { CCI_REG8(0x2b), 0x05 }, { CCI_REG8(0x1e), 0x17 }, { CCI_REG8(0x33), 0x07 },
	{ CCI_REG8(0x35), 0x07 }, { CCI_REG8(0x4a), 0x0c }, { CCI_REG8(0x3a), 0x05 }, { CCI_REG8(0x3b), 0x02 },
	{ CCI_REG8(0x3e), 0x00 }, { CCI_REG8(0x46), 0x01 }, { CCI_REG8(0x6d), 0x03 }, { CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x0e), 0x02 }, { CCI_REG8(0x0f), 0x1a }, { CCI_REG8(0x18), 0x00 }, { CCI_REG8(0x22), 0xff },
	{ CCI_REG8(0x23), 0x02 }, { CCI_REG8(0x17), 0x2c }, { CCI_REG8(0x19), 0x20 }, { CCI_REG8(0x1b), 0x06 },
	{ CCI_REG8(0x1c), 0x04 }, { CCI_REG8(0x20), 0x03 }, { CCI_REG8(0x30), 0x01 }, { CCI_REG8(0x33), 0x01 },
	{ CCI_REG8(0x31), 0x0a }, { CCI_REG8(0x32), 0x09 }, { CCI_REG8(0x38), 0x01 }, { CCI_REG8(0x39), 0x01 },
	{ CCI_REG8(0x3a), 0x01 }, { CCI_REG8(0x3b), 0x01 }, { CCI_REG8(0x4f), 0x04 }, { CCI_REG8(0x4e), 0x05 },
	{ CCI_REG8(0x50), 0x01 }, { CCI_REG8(0x35), 0x0c }, { CCI_REG8(0x45), 0x2a }, { CCI_REG8(0x46), 0x2a },
	{ CCI_REG8(0x47), 0x2a }, { CCI_REG8(0x48), 0x2a }, { CCI_REG8(0x4a), 0x2c }, { CCI_REG8(0x4b), 0x2c },
	{ CCI_REG8(0x4c), 0x2c }, { CCI_REG8(0x4d), 0x2c }, { CCI_REG8(0x56), 0x3a }, { CCI_REG8(0x57), 0x0a },
	{ CCI_REG8(0x58), 0x24 }, { CCI_REG8(0x59), 0x20 }, { CCI_REG8(0x5a), 0x0a }, { CCI_REG8(0x5b), 0xff },
	{ CCI_REG8(0x37), 0x0a }, { CCI_REG8(0x42), 0x0e }, { CCI_REG8(0x68), 0x90 }, { CCI_REG8(0x69), 0xcd },
	{ CCI_REG8(0x6a), 0x8f }, { CCI_REG8(0x7c), 0x0a }, { CCI_REG8(0x7d), 0x09 }, { CCI_REG8(0x7e), 0x09 },
	{ CCI_REG8(0x7f), 0x08 }, { CCI_REG8(0x83), 0x14 }, { CCI_REG8(0x84), 0x14 }, { CCI_REG8(0x86), 0x14 },
	{ CCI_REG8(0x87), 0x07 }, { CCI_REG8(0x88), 0x0f }, { CCI_REG8(0x94), 0x02 }, { CCI_REG8(0x98), 0xd1 },
	{ CCI_REG8(0xfe), 0x02 }, { CCI_REG8(0xfd), 0x03 }, { CCI_REG8(0x97), 0x78 }, { CCI_REG8(0x98), 0x78 },
	{ CCI_REG8(0x99), 0x78 }, { CCI_REG8(0x9a), 0x78 }, { CCI_REG8(0xa1), 0x40 }, { CCI_REG8(0xb1), 0x30 },
	{ CCI_REG8(0xae), 0x0d }, { CCI_REG8(0x88), 0x5b }, { CCI_REG8(0x89), 0x7c }, { CCI_REG8(0xb4), 0x05 },
	{ CCI_REG8(0x8c), 0x40 }, { CCI_REG8(0x8e), 0x40 }, { CCI_REG8(0x90), 0x40 }, { CCI_REG8(0x92), 0x40 },
	{ CCI_REG8(0x9b), 0x46 }, { CCI_REG8(0xac), 0x40 }, { CCI_REG8(0xfd), 0x00 }, { CCI_REG8(0x5a), 0x15 },
	{ CCI_REG8(0x74), 0x01 }, { CCI_REG8(0xfd), 0x00 }, { CCI_REG8(0x50), 0x40 }, { CCI_REG8(0x52), 0xb0 },
	{ CCI_REG8(0xfd), 0x01 }, { CCI_REG8(0x03), 0x70 }, { CCI_REG8(0x05), 0x10 }, { CCI_REG8(0x07), 0x20 },
	{ CCI_REG8(0x09), 0xb0 }, { CCI_REG8(0xfb), 0x01 }, { CCI_REG8(0xfd), 0x01 }, { CCI_REG8(0x12), 0x03 },
};

struct ov02b1b {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov02b1b_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
};

static inline struct ov02b1b *to_ov02b1b(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov02b1b, sd);
}

static int ov02b1b_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov02b1b *ov02b1b = container_of(ctrl->handler, struct ov02b1b,
					       ctrl_handler);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = OV02B1B_HEIGHT + ctrl->val - OV02B1B_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(ov02b1b->exposure,
					       OV02B1B_EXPOSURE_MIN, exp_max, 1,
					       min_t(s64, ov02b1b->exposure->val, exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_in_use(ov02b1b->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(ov02b1b->regmap, OV02B1B_REG_PAGE, 0x01, &ret);
		cci_write(ov02b1b->regmap, OV02B1B_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(ov02b1b->regmap, OV02B1B_REG_PAGE, 0x01, &ret);
		cci_write(ov02b1b->regmap, OV02B1B_REG_AGAIN, ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ov02b1b->dev);
	return ret;
}

static const struct v4l2_ctrl_ops ov02b1b_ctrl_ops = {
	.s_ctrl = ov02b1b_set_ctrl,
};

static int ov02b1b_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int ov02b1b_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0 || fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;
	fse->min_width = OV02B1B_WIDTH;
	fse->max_width = OV02B1B_WIDTH;
	fse->min_height = OV02B1B_HEIGHT;
	fse->max_height = OV02B1B_HEIGHT;
	return 0;
}

static int ov02b1b_set_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	fmt->format.width = OV02B1B_WIDTH;
	fmt->format.height = OV02B1B_HEIGHT;
	fmt->format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	return 0;
}

static int ov02b1b_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = OV02B1B_WIDTH,
			.height = OV02B1B_HEIGHT,
			.code = MEDIA_BUS_FMT_SBGGR10_1X10,
			.field = V4L2_FIELD_NONE,
			.colorspace = V4L2_COLORSPACE_RAW,
		},
	};

	*v4l2_subdev_state_get_format(state, 0) = fmt.format;
	return 0;
}

static int ov02b1b_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);
	int ret = 0;

	ret = pm_runtime_resume_and_get(ov02b1b->dev);
	if (ret < 0)
		return ret;

	cci_write(ov02b1b->regmap, CCI_REG8(0xfc), 0x01, &ret);
	if (ret)
		goto err_pm;
	fsleep(5000);

	ret = cci_multi_reg_write(ov02b1b->regmap, ov02b1b_init_regs,
				  ARRAY_SIZE(ov02b1b_init_regs), NULL);
	if (ret)
		goto err_pm;

	ret = __v4l2_ctrl_handler_setup(&ov02b1b->ctrl_handler);
	if (ret)
		goto err_pm;

	cci_write(ov02b1b->regmap, OV02B1B_REG_PAGE, 0x03, &ret);
	cci_write(ov02b1b->regmap, OV02B1B_REG_STREAM, OV02B1B_STREAM_ON, &ret);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_put(ov02b1b->dev);
	return ret;
}

static int ov02b1b_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   u32 pad, u64 streams_mask)
{
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);
	int ret = 0;

	cci_write(ov02b1b->regmap, OV02B1B_REG_PAGE, 0x03, &ret);
	cci_write(ov02b1b->regmap, OV02B1B_REG_STREAM, OV02B1B_STREAM_OFF, &ret);
	pm_runtime_put(ov02b1b->dev);
	return 0;
}

static const struct v4l2_subdev_video_ops ov02b1b_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov02b1b_pad_ops = {
	.enum_mbus_code = ov02b1b_enum_mbus_code,
	.enum_frame_size = ov02b1b_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov02b1b_set_fmt,
	.enable_streams = ov02b1b_enable_streams,
	.disable_streams = ov02b1b_disable_streams,
};

static const struct v4l2_subdev_ops ov02b1b_subdev_ops = {
	.video = &ov02b1b_video_ops,
	.pad = &ov02b1b_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov02b1b_internal_ops = {
	.init_state = ov02b1b_init_state,
};

static int ov02b1b_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);
	int ret;

	gpiod_set_value_cansleep(ov02b1b->reset_gpio, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(ov02b1b_supply_names),
				    ov02b1b->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ov02b1b->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(ov02b1b_supply_names),
				       ov02b1b->supplies);
		return ret;
	}

	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ov02b1b->reset_gpio, 0);
	usleep_range(10000, 12000);

	return 0;
}

static int ov02b1b_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);

	gpiod_set_value_cansleep(ov02b1b->reset_gpio, 1);
	clk_disable_unprepare(ov02b1b->xclk);
	regulator_bulk_disable(ARRAY_SIZE(ov02b1b_supply_names),
			       ov02b1b->supplies);
	return 0;
}

static int ov02b1b_identify(struct ov02b1b *ov02b1b)
{
	u64 id = 0;
	int ret = 0;

	cci_write(ov02b1b->regmap, OV02B1B_REG_PAGE, 0x00, &ret);
	cci_read(ov02b1b->regmap, OV02B1B_REG_CHIP_ID, &id, &ret);
	if (ret)
		return dev_err_probe(ov02b1b->dev, ret, "failed to read chip id\n");

	if (id != OV02B1B_CHIP_ID)
		return dev_err_probe(ov02b1b->dev, -ENODEV,
				     "chip id mismatch: expected 0x%04x, got 0x%04llx\n",
				     OV02B1B_CHIP_ID, id);

	dev_info(ov02b1b->dev, "detected OV02B1B (0x%04llx)\n", id);
	return 0;
}

static int ov02b1b_init_controls(struct ov02b1b *ov02b1b)
{
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &ov02b1b->ctrl_handler;
	struct v4l2_ctrl *link_freq, *hblank;
	s64 hb = OV02B1B_HTS - OV02B1B_WIDTH;
	int ret;

	ret = v4l2_fwnode_device_parse(ov02b1b->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 8);
	v4l2_ctrl_new_fwnode_properties(hdl, &ov02b1b_ctrl_ops, &props);

	link_freq = v4l2_ctrl_new_int_menu(hdl, &ov02b1b_ctrl_ops,
					   V4L2_CID_LINK_FREQ,
					   ARRAY_SIZE(ov02b1b_link_freqs) - 1,
					   0, ov02b1b_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &ov02b1b_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  OV02B1B_PIXEL_RATE, OV02B1B_PIXEL_RATE, 1,
			  OV02B1B_PIXEL_RATE);

	hblank = v4l2_ctrl_new_std(hdl, &ov02b1b_ctrl_ops,
				   V4L2_CID_HBLANK, hb, hb, 1, hb);
	if (hblank)
		hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov02b1b->vblank = v4l2_ctrl_new_std(hdl, &ov02b1b_ctrl_ops,
					    V4L2_CID_VBLANK,
					    OV02B1B_VTS_DEF - OV02B1B_HEIGHT,
					    OV02B1B_VTS_MAX - OV02B1B_HEIGHT,
					    1, OV02B1B_VTS_DEF - OV02B1B_HEIGHT);

	ov02b1b->exposure = v4l2_ctrl_new_std(hdl, &ov02b1b_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					      OV02B1B_EXPOSURE_MIN,
					      OV02B1B_VTS_DEF - OV02B1B_EXPOSURE_MARGIN,
					      1, 18);

	ov02b1b->gain = v4l2_ctrl_new_std(hdl, &ov02b1b_ctrl_ops,
					  V4L2_CID_ANALOGUE_GAIN,
					  OV02B1B_GAIN_MIN, OV02B1B_GAIN_MAX,
					  1, OV02B1B_GAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	ov02b1b->sd.ctrl_handler = hdl;
	return 0;
}

static int ov02b1b_probe(struct i2c_client *client)
{
	struct ov02b1b *ov02b1b;
	unsigned int i;
	int ret;

	ov02b1b = devm_kzalloc(&client->dev, sizeof(*ov02b1b), GFP_KERNEL);
	if (!ov02b1b)
		return -ENOMEM;

	ov02b1b->dev = &client->dev;

	ov02b1b->xclk = devm_v4l2_sensor_clk_get(ov02b1b->dev, NULL);
	if (IS_ERR(ov02b1b->xclk))
		return dev_err_probe(ov02b1b->dev, PTR_ERR(ov02b1b->xclk),
				     "failed to get xclk\n");

	if (clk_get_rate(ov02b1b->xclk) != OV02B1B_XCLK_FREQ)
		return dev_err_probe(ov02b1b->dev, -EINVAL,
				     "unsupported xclk rate %lu\n",
				     clk_get_rate(ov02b1b->xclk));

	for (i = 0; i < ARRAY_SIZE(ov02b1b_supply_names); i++)
		ov02b1b->supplies[i].supply = ov02b1b_supply_names[i];

	ret = devm_regulator_bulk_get(ov02b1b->dev, ARRAY_SIZE(ov02b1b_supply_names),
				      ov02b1b->supplies);
	if (ret)
		return dev_err_probe(ov02b1b->dev, ret, "failed to get regulators\n");

	ov02b1b->reset_gpio = devm_gpiod_get_optional(ov02b1b->dev, "reset",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(ov02b1b->reset_gpio))
		return dev_err_probe(ov02b1b->dev, PTR_ERR(ov02b1b->reset_gpio),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&ov02b1b->sd, client, &ov02b1b_subdev_ops);

	ov02b1b->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(ov02b1b->regmap))
		return dev_err_probe(ov02b1b->dev, PTR_ERR(ov02b1b->regmap),
				     "failed to init cci regmap\n");

	ret = ov02b1b_power_on(ov02b1b->dev);
	if (ret)
		return ret;

	ret = ov02b1b_identify(ov02b1b);
	if (ret)
		goto err_power_off;

	ret = ov02b1b_init_controls(ov02b1b);
	if (ret)
		goto err_power_off;

	ov02b1b->sd.internal_ops = &ov02b1b_internal_ops;
	ov02b1b->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov02b1b->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov02b1b->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov02b1b->sd.entity, 1, &ov02b1b->pad);
	if (ret)
		goto err_ctrl;

	ov02b1b->sd.state_lock = ov02b1b->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&ov02b1b->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(ov02b1b->dev);
	pm_runtime_enable(ov02b1b->dev);

	ret = v4l2_async_register_subdev_sensor(&ov02b1b->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(ov02b1b->dev);
	return 0;

err_pm:
	pm_runtime_disable(ov02b1b->dev);
	pm_runtime_set_suspended(ov02b1b->dev);
	v4l2_subdev_cleanup(&ov02b1b->sd);
err_entity:
	media_entity_cleanup(&ov02b1b->sd.entity);
err_ctrl:
	v4l2_ctrl_handler_free(&ov02b1b->ctrl_handler);
err_power_off:
	ov02b1b_power_off(ov02b1b->dev);
	return ret;
}

static void ov02b1b_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ov02b1b->ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		ov02b1b_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id ov02b1b_of_match[] = {
	{ .compatible = "ovti,ov02b1b" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov02b1b_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(ov02b1b_pm_ops, ov02b1b_power_off,
				 ov02b1b_power_on, NULL);

static struct i2c_driver ov02b1b_i2c_driver = {
	.driver = {
		.name = "ov02b1b",
		.of_match_table = ov02b1b_of_match,
		.pm = pm_sleep_ptr(&ov02b1b_pm_ops),
	},
	.probe = ov02b1b_probe,
	.remove = ov02b1b_remove,
};
module_i2c_driver(ov02b1b_i2c_driver);

MODULE_DESCRIPTION("OmniVision OV02B1B image sensor driver");
MODULE_LICENSE("GPL");
