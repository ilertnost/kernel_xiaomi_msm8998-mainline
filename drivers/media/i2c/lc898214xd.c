// SPDX-License-Identifier: GPL-2.0
/*
 * ON Semiconductor LC898214XD closed-loop VCM lens driver.
 *
 * Google Pixel 2 XL (taimen) rear camera AF actuator, addr 0xE4 (8-bit) on
 * CCI master 0. The part self-initialises from its internal EEPROM on
 * standby release (0xE0 = 0x01); the host then only writes 16-bit target
 * positions to 0xA0/0xA1 and the internal servo drives the coil. Register
 * map and gain/range values from the vendor libactuator_lc898214xd.so
 * (slave/init table at .data+0x80) and verified live over CCI i2c:
 * current position reads back from 0x3C/0x3D and tracks the target.
 *
 * ponytail: no runtime PM ties to the camera rails -- the actuator shares
 * the sensor's always-on cam_vio; standby release is idempotent and cheap,
 * so it is re-issued on every first control write after probe.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define LC898214XD_REG_STANDBY		0xe0	/* write 1: release, reads 0 when ready */
#define LC898214XD_REG_TARGET_MSB	0xa0
#define LC898214XD_REG_TARGET_LSB	0xa1
#define LC898214XD_REG_POS_MSB		0x3c
#define LC898214XD_REG_POS_LSB		0x3d

/*
 * Vendor af_tuning region params: infinity 0x144, macro 0xeff. Expose the
 * full span; userspace (libcamera) normalises.
 */
#define LC898214XD_POS_MIN		0
#define LC898214XD_POS_MAX		0x0fff
#define LC898214XD_POS_DEFAULT		0x0144

struct lc898214xd {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct i2c_client *client;
	bool awake;
};

static int lc898214xd_wake(struct lc898214xd *lens)
{
	int ret;

	if (lens->awake)
		return 0;

	ret = i2c_smbus_write_byte_data(lens->client, LC898214XD_REG_STANDBY, 1);
	if (ret < 0)
		return ret;

	usleep_range(5000, 6000);
	lens->awake = true;

	return 0;
}

static int lc898214xd_set_pos(struct lc898214xd *lens, u16 pos)
{
	int ret;

	ret = lc898214xd_wake(lens);
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(lens->client, LC898214XD_REG_TARGET_MSB,
					pos >> 8);
	if (ret < 0)
		return ret;

	return i2c_smbus_write_byte_data(lens->client, LC898214XD_REG_TARGET_LSB,
					 pos & 0xff);
}

static int lc898214xd_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898214xd *lens =
		container_of(ctrl->handler, struct lc898214xd, ctrls);

	if (ctrl->id == V4L2_CID_FOCUS_ABSOLUTE)
		return lc898214xd_set_pos(lens, ctrl->val);

	return -EINVAL;
}

static const struct v4l2_ctrl_ops lc898214xd_ctrl_ops = {
	.s_ctrl = lc898214xd_s_ctrl,
};

static const struct v4l2_subdev_ops lc898214xd_subdev_ops = { };

static int lc898214xd_probe(struct i2c_client *client)
{
	struct lc898214xd *lens;
	int ret;

	lens = devm_kzalloc(&client->dev, sizeof(*lens), GFP_KERNEL);
	if (!lens)
		return -ENOMEM;

	lens->client = client;

	v4l2_i2c_subdev_init(&lens->sd, client, &lc898214xd_subdev_ops);
	lens->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	lens->sd.entity.function = MEDIA_ENT_F_LENS;

	v4l2_ctrl_handler_init(&lens->ctrls, 1);
	v4l2_ctrl_new_std(&lens->ctrls, &lc898214xd_ctrl_ops,
			  V4L2_CID_FOCUS_ABSOLUTE,
			  LC898214XD_POS_MIN, LC898214XD_POS_MAX, 1,
			  LC898214XD_POS_DEFAULT);
	if (lens->ctrls.error) {
		ret = lens->ctrls.error;
		goto err_free_ctrls;
	}
	lens->sd.ctrl_handler = &lens->ctrls;

	ret = media_entity_pads_init(&lens->sd.entity, 0, NULL);
	if (ret < 0)
		goto err_free_ctrls;

	ret = v4l2_async_register_subdev(&lens->sd);
	if (ret < 0)
		goto err_clean_entity;

	return 0;

err_clean_entity:
	media_entity_cleanup(&lens->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&lens->ctrls);

	return ret;
}

static void lc898214xd_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898214xd *lens = container_of(sd, struct lc898214xd, sd);

	v4l2_async_unregister_subdev(&lens->sd);
	media_entity_cleanup(&lens->sd.entity);
	v4l2_ctrl_handler_free(&lens->ctrls);
}

static const struct of_device_id lc898214xd_of_table[] = {
	{ .compatible = "onnn,lc898214xd" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, lc898214xd_of_table);

static struct i2c_driver lc898214xd_i2c_driver = {
	.driver = {
		.name = "lc898214xd",
		.of_match_table = lc898214xd_of_table,
	},
	.probe = lc898214xd_probe,
	.remove = lc898214xd_remove,
};
module_i2c_driver(lc898214xd_i2c_driver);

MODULE_AUTHOR("Giuseppe Maggio <jertlok@proton.me>");
MODULE_DESCRIPTION("LC898214XD closed-loop VCM lens driver");
MODULE_LICENSE("GPL");
