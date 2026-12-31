/*
 * axs15231b_ts.c - AXS15231B I2C touchscreen driver for the open 3.18 port
 *
 * The stock closed-source kernel used CONFIG_TOUCHSCREEN_AXS_DRIVER
 * ("axs_ts" V2.1.6).  Its I2C wire protocol was recovered from the stock
 * kernel binary and differs from the commonly published 8-byte sequence:
 *
 *   touch report read (11-byte request, then 8-byte read):
 *     0xb5 0xab 0xa5 0x5a  0x00 0x00  0x00 0x08  0x00 0x00 0x00
 *
 *   SFR register read (11-byte request, then 1-byte read):
 *     0x5a 0xa5 0xab 0xb5  0x00 0x00  len_hi len_lo  0x00 0x80  reg
 *
 *   Report layout (8 bytes):
 *     buf[1] >> 4 must be 0; buf[1] & 0x0f is the point count (0 = no touch)
 *     buf[2..3] X (12 bit): ((buf[2] & 0x0f) << 8) | buf[3]
 *     buf[4..5] Y (12 bit): ((buf[4] & 0x0f) << 8) | buf[5]
 *     buf[4] >> 4 must be 0 for a valid point (checked by the stock driver)
 *   SFR 0x89 is the firmware version (read twice, must match).
 *
 * Earlier revisions of this driver sent only the first 8 bytes of the read
 * request.  The controller ACKed the transaction but returned stale/all-zero
 * bytes, so the driver registered and polled yet never reported a touch.
 *
 * The panel is powered by PMIC VGP1 ("vgp1", DTS touch@0 vtouch-supply).
 * VGP1 is enabled and held before the first transfer; if the first frame
 * fails the supply is power-cycled once to reset the controller.
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <linux/slab.h>
#include <linux/regulator/consumer.h>
#include <linux/fb.h>

#define AXS_I2C_ADDR		0x3b
#define AXS_CMD_LEN		11
#define AXS_READ_LEN		8
#define AXS_POLL_MS		10
#define AXS_ERR_POLL_MS		250
#define AXS_ERR_RECOVERY	4
#define AXS_STABLE_FRAMES	3
#define AXS_MOVE_TOL		24
#define AXS_MAX_JUMP		80

static int axs_bus = 1;
static int axs_x_max = 240;
static int axs_y_max = 1020;
static int axs_swap_xy;
static int axs_invert_x;
static int axs_invert_y;
/* 0 = keep whatever voltage the bootloader configured on VGP1 */
static int axs_vtouch_uv;
module_param(axs_bus, int, 0444);
module_param(axs_x_max, int, 0644);
module_param(axs_y_max, int, 0644);
module_param(axs_swap_xy, int, 0644);
module_param(axs_invert_x, int, 0644);
module_param(axs_invert_y, int, 0644);
module_param(axs_vtouch_uv, int, 0644);

static const u8 axs_read_cmd[AXS_CMD_LEN] = {
	0xb5, 0xab, 0xa5, 0x5a, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00
};

struct axs_ts {
	struct i2c_client *client;
	struct input_dev *input;
	struct delayed_work work;
	bool down;
	bool screen_on;
	unsigned long screen_on_jiffies;
	unsigned long last_dbg;
	unsigned long last_raw_dbg;
	unsigned long last_recovery;
	int raw_x, raw_y;
	int err_streak;
	int cand_x, cand_y, cand_cnt;
	int move_x, move_y, move_cnt;
	u8 last_raw[AXS_READ_LEN];
};

static struct axs_ts *axs_active_ts;
static struct regulator *axs_vtouch;

static void axs_vtouch_cycle(void)
{
	int ret, uv;

	if (!axs_vtouch || !axs_active_ts)
		return;
	if (time_before(jiffies, axs_active_ts->last_recovery + HZ * 5))
		return;
	axs_active_ts->last_recovery = jiffies;

	ret = regulator_disable(axs_vtouch);
	msleep(20);
	if (axs_vtouch_uv > 0)
		regulator_set_voltage(axs_vtouch, axs_vtouch_uv, axs_vtouch_uv);
	ret |= regulator_enable(axs_vtouch);
	msleep(50);
	uv = regulator_get_voltage(axs_vtouch);
	pr_info("axs15231b_ts: vtouch(vgp1) power cycle (ret=%d uv=%d)\n",
		ret, uv);
}

static void axs_vtouch_reset(void)
{
	int ret;

	if (!axs_vtouch)
		return;
	regulator_disable(axs_vtouch);
	msleep(20);
	if (axs_vtouch_uv > 0)
		regulator_set_voltage(axs_vtouch, axs_vtouch_uv, axs_vtouch_uv);
	ret = regulator_enable(axs_vtouch);
	if (ret)
		pr_warn("axs15231b_ts: vtouch(vgp1) enable failed (%d)\n", ret);
	msleep(50);
}

static int axs_vtouch_setup(void)
{
	int err, uv;

	if (axs_vtouch)
		return 0;
	axs_vtouch = regulator_get(NULL, "vgp1");
	if (IS_ERR(axs_vtouch)) {
		pr_warn("axs15231b_ts: vtouch(vgp1) get failed (%ld)\n",
			PTR_ERR(axs_vtouch));
		axs_vtouch = NULL;
		return -ENODEV;
	}
	if (axs_vtouch_uv > 0)
		regulator_set_voltage(axs_vtouch, axs_vtouch_uv, axs_vtouch_uv);
	err = regulator_enable(axs_vtouch);
	msleep(30);
	uv = regulator_get_voltage(axs_vtouch);
	pr_info("axs15231b_ts: vtouch(vgp1) enabled=%d uv=%d ret=%d\n",
		regulator_is_enabled(axs_vtouch), uv, err);
	return 0;
}

static int axs_read_sfr_reg(struct axs_ts *ts, u8 reg, u8 *val)
{
	u8 cmd[AXS_CMD_LEN] = {
		0x5a, 0xa5, 0xab, 0xb5, 0x00, 0x00, 0x00, 0x01, 0x00, 0x80, 0x00
	};
	int ret;

	cmd[10] = reg;
	ret = i2c_master_send(ts->client, cmd, AXS_CMD_LEN);
	if (ret != AXS_CMD_LEN)
		return ret < 0 ? ret : -EIO;
	ret = i2c_master_recv(ts->client, val, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	return 0;
}

static int axs_read_fw_version(struct axs_ts *ts, u8 *version)
{
	u8 v1, v2;
	int ret;

	ret = axs_read_sfr_reg(ts, 0x89, &v1);
	if (ret)
		return ret;
	ret = axs_read_sfr_reg(ts, 0x89, &v2);
	if (ret)
		return ret;
	if (v1 != v2)
		return -EIO;
	*version = v1;
	return 0;
}

static int axs_read_point(struct axs_ts *ts, int *x, int *y, bool *down)
{
	u8 buf[AXS_READ_LEN];
	int ret, rx, ry, count;

	*down = false;
	ret = i2c_master_send(ts->client, axs_read_cmd, AXS_CMD_LEN);
	if (ret != AXS_CMD_LEN)
		return ret < 0 ? ret : -EIO;
	ret = i2c_master_recv(ts->client, buf, AXS_READ_LEN);
	if (ret != AXS_READ_LEN)
		return ret < 0 ? ret : -EIO;

	memcpy(ts->last_raw, buf, AXS_READ_LEN);

	/*
	 * Match the stock axs_ts V2.1.6 parser:
	 *   - high nibble of buf[1] must be zero
	 *   - point count is in buf[1] & 0x0f (0 means no touch)
	 *   - high nibble of buf[4] must be zero for a point
	 * buf[0] and the high nibble of buf[2] are not part of the check.
	 */
	if ((buf[1] >> 4) != 0)
		return 0;
	count = buf[1] & 0x0f;
	if (count == 0)
		return 0;
	if ((buf[4] >> 4) != 0)
		return 0;

	if (time_after(jiffies, ts->last_raw_dbg + HZ)) {
		ts->last_raw_dbg = jiffies;
		pr_info("axs15231b_ts: frame data=%*ph\n",
			AXS_READ_LEN, ts->last_raw);
	}

	rx = ((buf[2] & 0x0f) << 8) | buf[3];
	ry = ((buf[4] & 0x0f) << 8) | buf[5];
	ts->raw_x = rx;
	ts->raw_y = ry;
	*x = rx;
	*y = ry;
	if (axs_swap_xy) {
		int tmp = *x;
		*x = *y;
		*y = tmp;
	}
	if (axs_invert_x)
		*x = axs_x_max - *x;
	if (axs_invert_y)
		*y = axs_y_max - *y;
	if (*x < 0)
		*x = 0;
	if (*x > axs_x_max)
		*x = axs_x_max;
	if (*y < 0)
		*y = 0;
	if (*y > axs_y_max)
		*y = axs_y_max;
	*down = true;
	return 0;
}

static void axs_poll_work(struct work_struct *work)
{
	struct axs_ts *ts = container_of(to_delayed_work(work), struct axs_ts, work);
	int x = 0, y = 0;
	bool down = false;
	int ret, interval = AXS_POLL_MS;

	if (!ts->screen_on)
		return;
	/* Discard stale frames right after display wake. */
	if (ts->screen_on_jiffies &&
	    time_before(jiffies, ts->screen_on_jiffies + msecs_to_jiffies(200))) {
		schedule_delayed_work(&ts->work, msecs_to_jiffies(AXS_POLL_MS));
		return;
	}

	ret = axs_read_point(ts, &x, &y, &down);
	if (ret) {
		if (++ts->err_streak == 1)
			pr_warn("axs15231b_ts: i2c-%d addr 0x%02x read error %d, backing off\n",
				ts->client->adapter->nr, ts->client->addr, ret);
		if (ts->err_streak >= AXS_ERR_RECOVERY)
			axs_vtouch_cycle();
		ts->cand_cnt = 0;
		ts->move_cnt = 0;
		interval = AXS_ERR_POLL_MS;
		goto resched;
	}
	ts->err_streak = 0;

	if (down) {
		if (ts->cand_cnt && abs(x - ts->cand_x) <= AXS_MOVE_TOL &&
		    abs(y - ts->cand_y) <= AXS_MOVE_TOL) {
			ts->cand_cnt++;
		} else {
			ts->cand_x = x;
			ts->cand_y = y;
			ts->cand_cnt = 1;
		}
		if (!ts->down) {
			if (ts->cand_cnt >= AXS_STABLE_FRAMES) {
				ts->down = true;
				ts->move_x = x;
				ts->move_y = y;
				ts->move_cnt = 1;
				input_mt_slot(ts->input, 0);
				input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
				input_report_abs(ts->input, ABS_MT_POSITION_X, x);
				input_report_abs(ts->input, ABS_MT_POSITION_Y, y);
				input_report_key(ts->input, BTN_TOUCH, 1);
				input_sync(ts->input);
				if (time_after(jiffies, ts->last_dbg + HZ / 2)) {
					ts->last_dbg = jiffies;
					pr_info("axs15231b_ts: raw=(%d,%d) mapped=(%d,%d) data=%*ph\n",
						ts->raw_x, ts->raw_y, x, y,
						AXS_READ_LEN, ts->last_raw);
				}
			}
		} else {
			/* Reject impossible single-frame jumps and require two
			 * consistent frames before moving an active contact. */
			if (abs(x - ts->move_x) <= AXS_MAX_JUMP &&
			    abs(y - ts->move_y) <= AXS_MAX_JUMP) {
				if (abs(x - ts->move_x) <= AXS_MOVE_TOL &&
				    abs(y - ts->move_y) <= AXS_MOVE_TOL)
					ts->move_cnt++;
				else
					ts->move_cnt = 1;
				ts->move_x = x;
				ts->move_y = y;
			} else {
				ts->move_cnt = 0;
			}
			if (ts->move_cnt >= 2) {
				input_mt_slot(ts->input, 0);
				input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
				input_report_abs(ts->input, ABS_MT_POSITION_X, x);
				input_report_abs(ts->input, ABS_MT_POSITION_Y, y);
				input_sync(ts->input);
			}
		}
	} else {
		ts->cand_cnt = 0;
		ts->move_cnt = 0;
		if (ts->down) {
			ts->down = false;
			input_mt_slot(ts->input, 0);
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
			input_report_key(ts->input, BTN_TOUCH, 0);
			input_sync(ts->input);
		}
	}

resched:
	schedule_delayed_work(&ts->work, msecs_to_jiffies(interval));
}

static int axs_fb_notifier(struct notifier_block *nb, unsigned long event, void *data)
{
	struct fb_event *evdata = data;
	int blank;

	if (event != FB_EVENT_BLANK || !axs_active_ts)
		return 0;

	blank = *(int *)evdata->data;
	if (blank == FB_BLANK_POWERDOWN) {
		axs_active_ts->screen_on = false;
		axs_active_ts->cand_cnt = 0;
		axs_active_ts->move_cnt = 0;
		if (axs_active_ts->down) {
			axs_active_ts->down = false;
			input_mt_slot(axs_active_ts->input, 0);
			input_mt_report_slot_state(axs_active_ts->input, MT_TOOL_FINGER, false);
			input_report_key(axs_active_ts->input, BTN_TOUCH, 0);
			input_sync(axs_active_ts->input);
		}
		pr_info("axs15231b_ts: fb blank, polling stopped\n");
	} else if (blank == FB_BLANK_UNBLANK) {
		axs_active_ts->screen_on = true;
		axs_active_ts->screen_on_jiffies = jiffies;
		axs_active_ts->err_streak = 0;
		axs_active_ts->cand_cnt = 0;
		axs_active_ts->move_cnt = 0;
		schedule_delayed_work(&axs_active_ts->work, msecs_to_jiffies(AXS_POLL_MS));
		pr_info("axs15231b_ts: fb unblank, polling restarted\n");
	}
	return 0;
}

static struct notifier_block axs_fb_nb = {
	.notifier_call = axs_fb_notifier,
};

static int axs_ts_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct axs_ts *ts;
	struct input_dev *input;
	int err, x, y;
	bool down = false;
	u8 ver = 0;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	ts = kzalloc(sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	input = input_allocate_device();
	if (!input) {
		kfree(ts);
		return -ENOMEM;
	}

	ts->client = client;
	ts->input = input;
	ts->screen_on = true;
	i2c_set_clientdata(client, ts);

	/* Power the panel (VGP1) before the first I2C transfer. */
	axs_vtouch_setup();
	msleep(20);

	err = axs_read_point(ts, &x, &y, &down);
	if (err) {
		pr_warn("axs15231b_ts: i2c-%d addr 0x%02x no response (%d), resetting vgp1\n",
			client->adapter->nr, client->addr, err);
		axs_vtouch_reset();
		err = axs_read_point(ts, &x, &y, &down);
	}
	if (err) {
		pr_err("axs15231b_ts: i2c-%d addr 0x%02x still not responding (%d)\n",
		       client->adapter->nr, client->addr, err);
		goto err_free;
	}

	err = axs_read_fw_version(ts, &ver);
	pr_info("axs15231b_ts: i2c-%d addr 0x%02x answered, fwver=%s0x%02x raw=%*ph\n",
		client->adapter->nr, client->addr,
		err ? "read-failed " : "", ver, AXS_READ_LEN, ts->last_raw);

	input->name = "axs15231b_ts";
	input->phys = "input/axs15231b_ts";
	input->id.bustype = BUS_I2C;
	input->dev.parent = &client->dev;
	set_bit(EV_ABS, input->evbit);
	set_bit(EV_KEY, input->evbit);
	set_bit(BTN_TOUCH, input->keybit);
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, axs_x_max, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, axs_y_max, 0, 0);
	err = input_mt_init_slots(input, 1, INPUT_MT_DIRECT);
	if (err)
		goto err_free;

	err = input_register_device(input);
	if (err)
		goto err_free;

	INIT_DELAYED_WORK(&ts->work, axs_poll_work);
	axs_active_ts = ts;
	fb_register_client(&axs_fb_nb);
	schedule_delayed_work(&ts->work, msecs_to_jiffies(AXS_POLL_MS));
	pr_info("axs15231b_ts: ready on i2c-%d addr 0x%02x, %dx%d\n",
		client->adapter->nr, client->addr, axs_x_max, axs_y_max);
	return 0;

err_free:
	input_free_device(input);
	kfree(ts);
	return err;
}

static int axs_ts_remove(struct i2c_client *client)
{
	struct axs_ts *ts = i2c_get_clientdata(client);

	fb_unregister_client(&axs_fb_nb);
	cancel_delayed_work_sync(&ts->work);
	if (axs_active_ts == ts)
		axs_active_ts = NULL;
	input_unregister_device(ts->input);
	if (axs_vtouch) {
		regulator_disable(axs_vtouch);
		regulator_put(axs_vtouch);
		axs_vtouch = NULL;
	}
	kfree(ts);
	return 0;
}

static const struct i2c_device_id axs_ts_id[] = {
	{ "axs15231b_ts", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, axs_ts_id);

static struct i2c_driver axs_ts_driver = {
	.driver = {
		.name = "axs15231b_ts",
	},
	.probe = axs_ts_probe,
	.remove = axs_ts_remove,
	.id_table = axs_ts_id,
};

static int __init axs_ts_init(void)
{
	struct i2c_adapter *adap;
	struct i2c_board_info info = {
		I2C_BOARD_INFO("axs15231b_ts", AXS_I2C_ADDR)
	};
	struct i2c_client *client;

	adap = i2c_get_adapter(axs_bus);
	if (!adap) {
		pr_err("axs15231b_ts: i2c adapter %d not found\n", axs_bus);
		return -ENODEV;
	}
	client = i2c_new_device(adap, &info);
	i2c_put_adapter(adap);
	if (!client) {
		pr_err("axs15231b_ts: failed to instantiate i2c-%d client\n", axs_bus);
		return -ENODEV;
	}
	return i2c_register_driver(THIS_MODULE, &axs_ts_driver);
}

static void __exit axs_ts_exit(void)
{
	i2c_del_driver(&axs_ts_driver);
}

late_initcall(axs_ts_init);
module_exit(axs_ts_exit);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("AXS15231B I2C touchscreen driver");
