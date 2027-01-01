// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hynitron CST66xx I2C touch controller.
 *
 * This family uses four-byte commands and checksummed reports. Keep the
 * controller in application mode and use its factory-installed firmware.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <asm/unaligned.h>

#define CST66XX_CMD_PREPARE	0xd0000400
#define CST66XX_CMD_INFO	0xd0030000
#define CST66XX_CMD_REPORT	0xd0070000
#define CST66XX_CMD_ACK		0xd00002ab
#define CST66XX_CMD_SLEEP	0xd00022ab

#define CST66XX_SLOTS		5
#define CST66XX_RECORDS		10
#define CST66XX_RECORD_SIZE	5
#define CST66XX_HEADER_SIZE	4
#define CST66XX_TOUCH_REPORT	0xff

struct cst66xx {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct gpio_desc *reset;
	bool restarting;
};

static int cst66xx_cmd(struct cst66xx *ts, u32 cmd)
{
	__be32 data = cpu_to_be32(cmd);
	int ret;

	ret = i2c_master_send(ts->client, (u8 *)&data, sizeof(data));
	return ret == sizeof(data) ? 0 : ret < 0 ? ret : -EIO;
}

/* The controller expects a STOP between the command and the read. */
static int cst66xx_recv(struct cst66xx *ts, u8 *data, int len)
{
	int ret = i2c_master_recv(ts->client, data, len);

	return ret == len ? 0 : ret < 0 ? ret : -EIO;
}

static int cst66xx_prepare(struct cst66xx *ts)
{
	/* Each mode transition starts with two wake commands. */
	cst66xx_cmd(ts, CST66XX_CMD_PREPARE);
	usleep_range(1000, 1500);
	return cst66xx_cmd(ts, CST66XX_CMD_PREPARE);
}

static int cst66xx_start(struct cst66xx *ts, unsigned int settle_ms)
{
	static const u32 normal_mode[] = { 0xd0000000, 0xd0000c00, 0xd0000100 };
	u8 info[50];
	int ret, attempt;
	unsigned int i;

	gpiod_set_value_cansleep(ts->reset, 1);
	usleep_range(8000, 9000);
	gpiod_set_value_cansleep(ts->reset, 0);
	/* The first command can still NACK 80 ms after initial power-up. */
	msleep(settle_ms);

	for (attempt = 0; attempt < 4; attempt++) {
		ret = cst66xx_prepare(ts);
		if (ret)
			continue;
		for (i = 0; i < ARRAY_SIZE(normal_mode); i++) {
			ret = cst66xx_cmd(ts, normal_mode[i]);
			if (ret)
				break;
		}
		if (ret)
			continue;

		ret = cst66xx_cmd(ts, CST66XX_CMD_INFO);
		if (ret)
			continue;
		ret = cst66xx_recv(ts, info, sizeof(info));
		if (ret)
			continue;
		if (get_unaligned_le16(info + 2) == 0xcaca)
			return 0;
		ret = -ENODEV;
	}

	return ret;
}

/* Read the header and one record first, then continue at the same cursor. */
static int cst66xx_read_report(struct cst66xx *ts, u8 *data)
{
	const unsigned int first = CST66XX_HEADER_SIZE + CST66XX_RECORD_SIZE;
	u16 sum = 0x55;
	unsigned int i, count;
	int ret;

	ret = cst66xx_cmd(ts, CST66XX_CMD_REPORT);
	if (ret)
		return ret;
	ret = cst66xx_recv(ts, data, first);
	if (ret)
		return ret;

	count = (data[3] >> 4) + (data[3] & 0x0f);
	if (count > CST66XX_RECORDS)
		return -EPROTO;
	if (count > 1) {
		ret = cst66xx_recv(ts, data + first,
				   (count - 1) * CST66XX_RECORD_SIZE);
		if (ret)
			return ret;
	}

	for (i = 0; i < count * CST66XX_RECORD_SIZE; i++)
		sum += data[CST66XX_HEADER_SIZE + i];

	return sum == get_unaligned_le16(data) ? 0 : -EBADMSG;
}

static void cst66xx_report(struct cst66xx *ts, const u8 *data)
{
	unsigned int keys = data[3] >> 4;
	unsigned int touches = data[3] & 0x0f;
	const u8 *p = data + CST66XX_HEADER_SIZE + keys * CST66XX_RECORD_SIZE;
	unsigned int i;

	/* Key records precede contacts. This panel has no virtual keys. */
	if (data[2] != CST66XX_TOUCH_REPORT || (keys && !touches))
		return;

	for (i = 0; i < touches; i++, p += CST66XX_RECORD_SIZE) {
		unsigned int id = p[4] & 0x0f;
		unsigned int x, y;

		if (id >= CST66XX_SLOTS || !(p[4] >> 4))
			continue;
		x = p[0] | ((p[3] & 0x0f) << 8);
		y = p[1] | ((p[3] & 0xf0) << 4);
		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop,
				       min(x, ts->prop.max_x),
				       min(y, ts->prop.max_y), true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, p[2] >> 3);
		input_report_abs(ts->input, ABS_MT_PRESSURE, p[2]);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static irqreturn_t cst66xx_irq(int irq, void *dev_id)
{
	struct cst66xx *ts = dev_id;

	/* A reset can pull INT low before the report RAM is valid. */
	return READ_ONCE(ts->restarting) ? IRQ_HANDLED : IRQ_WAKE_THREAD;
}

static irqreturn_t cst66xx_irq_thread(int irq, void *dev_id)
{
	struct cst66xx *ts = dev_id;
	u8 data[CST66XX_HEADER_SIZE + CST66XX_RECORDS * CST66XX_RECORD_SIZE];
	int ret, ack;

	ret = cst66xx_read_report(ts, data);
	if (ret)
		ret = cst66xx_read_report(ts, data);

	/* Always release the report latch, including after a checksum error. */
	ack = cst66xx_cmd(ts, CST66XX_CMD_ACK);
	if (ret || ack)
		dev_warn_ratelimited(&ts->client->dev,
				     "touch report failed (%d, ack %d)\n", ret, ack);

	if (!ret) {
		cst66xx_report(ts, data);
	} else {
		/* A discarded frame could have contained the final release. */
		input_mt_sync_frame(ts->input);
		input_sync(ts->input);
	}
	return IRQ_HANDLED;
}

static int cst66xx_suspend(struct device *dev)
{
	struct cst66xx *ts = dev_get_drvdata(dev);
	int ret;

	disable_irq(ts->client->irq);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	ret = cst66xx_prepare(ts);
	if (!ret)
		ret = cst66xx_cmd(ts, CST66XX_CMD_SLEEP);
	if (ret)
		enable_irq(ts->client->irq);
	return ret;
}

static int cst66xx_resume(struct device *dev)
{
	struct cst66xx *ts = dev_get_drvdata(dev);
	int ret;

	/* Drain reset edges as they occur. Keeping this edge-triggered IRQ
	 * masked until after reset would replay them as touch reports.
	 */
	WRITE_ONCE(ts->restarting, true);
	enable_irq(ts->client->irq);
	ret = cst66xx_start(ts, 80);
	if (!ret)
		ret = cst66xx_cmd(ts, CST66XX_CMD_ACK);
	WRITE_ONCE(ts->restarting, false);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cst66xx_pm_ops, cst66xx_suspend, cst66xx_resume);

static int cst66xx_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct cst66xx *ts;
	struct input_dev *input;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	if (client->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "missing interrupt\n");

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->client = client;
	i2c_set_clientdata(client, ts);

	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "missing reset GPIO\n");

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supply\n");
	ret = cst66xx_start(ts, 120);
	if (ret)
		return dev_err_probe(dev, ret, "controller identification failed\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	ts->input = input;
	input->name = "Hynitron CST66xx Touchscreen";
	input->id.bustype = BUS_I2C;
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 31, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);
	if (!ts->prop.max_x || !ts->prop.max_y)
		return dev_err_probe(dev, -EINVAL, "missing touchscreen dimensions\n");

	ret = input_mt_init_slots(input, CST66XX_SLOTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	ret = input_register_device(input);
	if (ret)
		return ret;

	return devm_request_threaded_irq(dev, client->irq, cst66xx_irq,
					 cst66xx_irq_thread, IRQF_ONESHOT,
					 dev_name(dev), ts);
}

static const struct of_device_id cst66xx_of_match[] = {
	{ .compatible = "hynitron,cst66xx" },
	{ }
};
MODULE_DEVICE_TABLE(of, cst66xx_of_match);

static struct i2c_driver cst66xx_driver = {
	.driver = {
		.name = "hynitron_cst66xx",
		.of_match_table = cst66xx_of_match,
		.pm = pm_sleep_ptr(&cst66xx_pm_ops),
	},
	.probe = cst66xx_probe,
};
module_i2c_driver(cst66xx_driver);

MODULE_DESCRIPTION("Hynitron CST66xx touchscreen");
MODULE_LICENSE("GPL");
