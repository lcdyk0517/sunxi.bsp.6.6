// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * dArsOS handheld joypad, derived from the ROCKNIX joypad driver
 *
 * Copyright (C) 2024 ROCKNIX (https://github.com/ROCKNIX)
 */


#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/serdev.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/pwm.h>
#include <linux/random.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <asm/unaligned.h>

#define DRV_NAME "darsos-joypad"

/* Keep SDL button indices stable even on boards without stick switches. */
static const u16 buttons[] = {
	BTN_SOUTH, BTN_EAST, BTN_NORTH, BTN_WEST, BTN_TL, BTN_TR,
	BTN_TL2, BTN_TR2, BTN_SELECT, BTN_START, BTN_MODE, BTN_THUMBL,
	BTN_THUMBR, BTN_DPAD_UP, BTN_DPAD_DOWN, BTN_DPAD_LEFT, BTN_DPAD_RIGHT,
	BTN_TRIGGER_HAPPY1,
};
static const u16 axes[] = { ABS_X, ABS_Y, ABS_RX, ABS_RY };
static const char * const axis_names[] = { "x", "y", "rx", "ry" };

struct pad_axis {
	struct iio_channel *adc;
	unsigned int selector;
	int center;
	int nominal_mv;
	int low_mv;
	bool invert;
};

struct pad_key {
	u32 code;
	struct gpio_desc *gpio;
	struct pwm_device *pwm;
	struct iio_channel *adc;
	u32 low, high;
	const char *channel;
	int sample;
	struct pad_key *source;
};

struct joypad {
	struct device *dev;
	struct input_dev *input;
	struct input_handler mode;
	struct mutex frame_lock;
	struct pad_axis axis[4];
	struct gpio_descs *mux;
	u32 settle_us, half_mv, deadzone;
	struct gpio_desc *motor;
	struct pwm_device *pwm;
	struct pwm_state state;
	bool inverted;
	u8 serial_axes;
	int serial_xy[ARRAY_SIZE(axes)];
	unsigned long serial_deadline;
	bool switchable_dpad;
	bool dpad_as_stick;
	struct work_struct rumble;
	unsigned int level;
	unsigned int nkeys;
	struct pad_key keys[];
};

static bool joypad_mode_filter(struct input_handle *handle,
			       unsigned int type, unsigned int code, int value)
{
	struct joypad *joypad = handle->private;

	if (type != EV_KEY || code != KEY_HOME)
		return false;

	if (joypad && joypad->input) {
		input_report_key(joypad->input, BTN_MODE, value);
		input_sync(joypad->input);
	}
	return true;
}

static int joypad_mode_connect(struct input_handler *handler,
			       struct input_dev *dev,
			       const struct input_device_id *id)
{
	struct joypad *joypad = handler->private;
	struct input_handle *handle;
	int error;

	if (!joypad || !dev->name || strcmp(dev->name, "sunxi-keyboard"))
		return -ENODEV;
	if (!test_bit(KEY_HOME, dev->keybit))
		return -ENODEV;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->private = joypad;
	handle->dev = dev;
	handle->handler = handler;
	handle->name = "darsos-joypad-mode";

	error = input_register_handle(handle);
	if (error) {
		kfree(handle);
		return error;
	}

	error = input_open_device(handle);
	if (error) {
		input_unregister_handle(handle);
		kfree(handle);
		return error;
	}

	dev_info(joypad->dev, "mode key source: %s\n", dev->name);
	return 0;
}

static void joypad_mode_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id joypad_mode_ids[] = {
	{ .driver_info = 1 },
	{ },
};

static const struct input_handler joypad_mode_handler = {
	.filter = joypad_mode_filter,
	.connect = joypad_mode_connect,
	.disconnect = joypad_mode_disconnect,
	.name = "darsos-joypad-mode",
	.id_table = joypad_mode_ids,
};

static int read_axis(struct joypad *pad, struct pad_axis *axis, int *mv)
{
	int i;

	if (pad->mux) {
		for (i = 0; i < pad->mux->ndescs; i++)
			gpiod_set_value_cansleep(pad->mux->desc[i],
						 !!(axis->selector & BIT(i)));
		usleep_range(pad->settle_us, pad->settle_us + 50);
	}
	return iio_read_channel_processed(axis->adc, mv);
}

static int pad_open(struct input_dev *input)
{
	struct joypad *pad = input_get_drvdata(input);
	int i, mv;

	for (i = 0; i < ARRAY_SIZE(axes); i++) {
		struct pad_axis *axis = &pad->axis[i];

		if (!axis->adc)
			continue;
		if (axis->nominal_mv) {
			int span = axis->nominal_mv - axis->low_mv;

			/* Ignore a stick held near a stop while opening the pad. */
			axis->center = axis->nominal_mv;
			if (!read_axis(pad, axis, &mv) &&
			    mv >= axis->nominal_mv - span / 4 &&
			    mv <= axis->nominal_mv + span / 4)
				axis->center = mv;
			continue;
		}
		axis->center = pad->half_mv;
		if (!read_axis(pad, axis, &mv) && mv > pad->half_mv / 2 &&
		    mv < pad->half_mv * 3 / 2)
			axis->center = mv;
	}
	return 0;
}

static void poll_stick(struct joypad *pad, int first)
{
	int i, mv, v[2], mag, dz = pad->deadzone;

	if (!pad->axis[first].adc)
		return;
	for (i = 0; i < 2; i++) {
		struct pad_axis *axis = &pad->axis[first + i];

		if (read_axis(pad, axis, &mv) < 0)
			return;
		if (axis->nominal_mv) {
			/* Normalize unequal potentiometer travel before the radial dead zone. */
			int span = axis->center - axis->low_mv;

			mv = clamp(mv, axis->low_mv, axis->center + span) - axis->center;
			mv = mv * (int)pad->half_mv / span;
		} else {
			mv = clamp(mv - axis->center, -(int)pad->half_mv, (int)pad->half_mv);
		}
		v[i] = axis->invert ? -mv : mv;
	}

	mag = int_sqrt(v[0] * v[0] + v[1] * v[1]);
	for (i = 0; i < 2; i++) {
		int value = 0;

		if (mag > dz)
			value = div_s64((s64)v[i] * (mag - dz) * 32767,
					mag * (pad->half_mv - dz));
		input_report_abs(pad->input, axes[first + i],
				 clamp(value, -32768, 32767));
	}
}

static int sample_key(struct pad_key *key)
{
	struct pwm_capture capture = {};
	int ret, value;

	if (key->gpio)
		return gpiod_get_value_cansleep(key->gpio);
	if (key->pwm) {
		ret = pwm_capture(key->pwm, &capture, 10);
		if (ret < 0 || !capture.period || capture.duty_cycle > capture.period)
			return -ENODATA;
		value = div_u64((u64)capture.duty_cycle * 1000, capture.period);
	} else {
		ret = iio_read_channel_processed(key->adc, &value);
		if (ret < 0 || value < 0)
			return -EIO;
	}
	return value;
}

static ssize_t dpad_as_stick_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct joypad *pad = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(pad->dpad_as_stick));
}

static ssize_t dpad_as_stick_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct joypad *pad = dev_get_drvdata(dev);
	bool enabled;
	int ret = kstrtobool(buf, &enabled);

	if (ret)
		return ret;
	WRITE_ONCE(pad->dpad_as_stick, enabled);
	return count;
}
static DEVICE_ATTR_RW(dpad_as_stick);

static struct attribute *dpad_attrs[] = {
	&dev_attr_dpad_as_stick.attr,
	NULL,
};
ATTRIBUTE_GROUPS(dpad);

static void report_dpad(struct joypad *pad, const bool *dir, bool mode)
{
	struct input_dev *input = pad->input;
	bool stick = READ_ONCE(pad->dpad_as_stick) && !mode;
	int x = dir[BTN_DPAD_RIGHT - BTN_DPAD_UP] - dir[BTN_DPAD_LEFT - BTN_DPAD_UP];
	int y = dir[BTN_DPAD_DOWN - BTN_DPAD_UP] - dir[0];
	int i;

	/* Release the inactive mapping even if a direction is held at switch time. */
	for (i = BTN_DPAD_UP; i <= BTN_DPAD_RIGHT; i++)
		input_report_key(input, i, !stick && dir[i - BTN_DPAD_UP]);
	input_report_abs(input, ABS_X, stick ? x * 32767 : 0);
	input_report_abs(input, ABS_Y, stick ? y * 32767 : 0);
}

static void pad_poll(struct input_dev *input)
{
	struct joypad *pad = input_get_drvdata(input);
	bool dir[BTN_DPAD_RIGHT - BTN_DPAD_UP + 1] = {};
	bool mode = false;
	int i, value;

	for (i = 0; i < pad->nkeys; i++) {
		struct pad_key *key = &pad->keys[i];
		bool pressed;

		/* Sample each resistor ladder or PWM input once per scan. */
		if (!key->source)
			key->sample = sample_key(key);
		value = key->source ? key->source->sample : key->sample;
		if (value < 0 && !key->pwm)
			continue;
		pressed = value >= 0 && value >= key->low && value < key->high;
		if (pad->switchable_dpad && key->code >= BTN_DPAD_UP &&
		    key->code <= BTN_DPAD_RIGHT) {
			dir[key->code - BTN_DPAD_UP] = pressed;
			continue;
		}
		if (key->code == BTN_MODE)
			mode = pressed;
		input_report_key(input, key->code, pressed);
	}
	if (pad->switchable_dpad)
		report_dpad(pad, dir, mode);
	if (pad->serial_axes) {
		bool valid;

		mutex_lock(&pad->frame_lock);
		valid = time_before(jiffies, pad->serial_deadline);
		for (i = 0; i < pad->serial_axes; i++)
			input_report_abs(input, axes[i], valid ? pad->serial_xy[i] : 0);
		mutex_unlock(&pad->frame_lock);
	} else {
		poll_stick(pad, 0);
		poll_stick(pad, 2);
	}
	input_sync(input);
}

static int set_motor(struct joypad *pad, unsigned int level)
{
	u64 duty;

	if (pad->motor) {
		gpiod_set_value_cansleep(pad->motor, !!level);
		return 0;
	}
	duty = mul_u64_u32_div(pad->state.period, level, U16_MAX);
	pad->state.duty_cycle = pad->inverted ? pad->state.period - duty : duty;
	return pwm_apply_might_sleep(pad->pwm, &pad->state);
}

static void motor_work(struct work_struct *work)
{
	struct joypad *pad = container_of(work, struct joypad, rumble);

	if (set_motor(pad, READ_ONCE(pad->level)))
		dev_warn_ratelimited(pad->dev, "cannot update rumble PWM\n");
}

/* The memless callback runs with the input event spinlock held. */
static int play_effect(struct input_dev *input, void *data, struct ff_effect *effect)
{
	struct joypad *pad = data;

	WRITE_ONCE(pad->level, max(effect->u.rumble.strong_magnitude,
				   effect->u.rumble.weak_magnitude));
	schedule_work(&pad->rumble);
	return 0;
}

static void stop_motor(void *data)
{
	struct joypad *pad = data;

	cancel_work_sync(&pad->rumble);
	set_motor(pad, 0);
}

static int setup_motor(struct joypad *pad)
{
	struct device *dev = pad->dev;
	int ret;

	pad->motor = devm_gpiod_get_optional(dev, "rumble", GPIOD_OUT_LOW);
	if (IS_ERR(pad->motor))
		return PTR_ERR(pad->motor);
	if (device_property_match_string(dev, "pwm-names", "rumble") >= 0) {
		if (pad->motor)
			return -EINVAL;
		pad->pwm = devm_pwm_get(dev, "rumble");
		if (IS_ERR(pad->pwm))
			return PTR_ERR(pad->pwm);
		pad->inverted = device_property_read_bool(dev, "invert-rumble");
		pwm_init_state(pad->pwm, &pad->state);
		pad->state.enabled = true;
	} else if (!pad->motor) {
		return 0;
	}

	INIT_WORK(&pad->rumble, motor_work);
	ret = set_motor(pad, 0);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, stop_motor, pad);
}

static int setup_axis_calibration(struct joypad *pad)
{
	struct device_node *np = pad->dev->of_node;
	u32 low[ARRAY_SIZE(axes)], center[ARRAY_SIZE(axes)];
	int i;

	if (!of_property_present(np, "darsos,axis-low-mv") &&
	    !of_property_present(np, "darsos,axis-center-mv"))
		return 0;

	/* These arrays use input axis order X, Y, RX, RY, independent of mux order. */
	if (of_property_count_u32_elems(np, "darsos,axis-low-mv") != ARRAY_SIZE(axes) ||
	    of_property_count_u32_elems(np, "darsos,axis-center-mv") != ARRAY_SIZE(axes) ||
	    of_property_read_u32_array(np, "darsos,axis-low-mv", low, ARRAY_SIZE(low)) ||
	    of_property_read_u32_array(np, "darsos,axis-center-mv", center, ARRAY_SIZE(center)))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(axes); i++) {
		if (!pad->axis[i].adc || center[i] > 10000 || low[i] >= center[i])
			return -EINVAL;
		pad->axis[i].low_mv = low[i];
		pad->axis[i].nominal_mv = center[i];
	}
	return 0;
}

static int setup_sticks(struct joypad *pad)
{
	struct device *dev = pad->dev;
	struct device_node *np = dev->of_node;
	struct iio_channel *shared = NULL;
	struct gpio_desc *enable;
	const char *name;
	char prop[20];
	int i, n, idx, ret;

	pad->half_mv = 900;
	pad->settle_us = 100;
	of_property_read_u32(np, "axis-half-range-mv", &pad->half_mv);
	of_property_read_u32(np, "button-adc-deadzone", &pad->deadzone);
	of_property_read_u32(np, "mux-settle-us", &pad->settle_us);
	if (pad->half_mv > 10000 || pad->deadzone >= pad->half_mv ||
	    !pad->settle_us || pad->settle_us > 10000)
		return -EINVAL;

	if (of_property_present(np, "vdd-supply")) {
		ret = devm_regulator_get_enable(dev, "vdd");
		if (ret)
			return ret;
	}
	enable = devm_gpiod_get_optional(dev, "adc-power", GPIOD_OUT_HIGH);
	if (IS_ERR(enable))
		return PTR_ERR(enable);

	pad->mux = devm_gpiod_get_array_optional(dev, "mux", GPIOD_OUT_LOW);
	if (IS_ERR(pad->mux))
		return PTR_ERR(pad->mux);
	if (pad->mux) {
		n = of_property_count_strings(np, "mux-axes");
		if ((n != 2 && n != 4) || pad->mux->ndescs != (n == 4 ? 2 : 1))
			return -EINVAL;
		enable = devm_gpiod_get_optional(dev, "mux-enable", GPIOD_OUT_HIGH);
		if (IS_ERR(enable))
			return PTR_ERR(enable);
		shared = devm_iio_channel_get(dev, "mux");
		if (IS_ERR(shared))
			return PTR_ERR(shared);
	} else {
		if (of_property_present(np, "mux-axes"))
			return -EINVAL;
		n = ARRAY_SIZE(axes);
	}
	for (i = 0; i < n; i++) {
		struct pad_axis *axis;

		if (shared) {
			if (of_property_read_string_index(np, "mux-axes", i, &name))
				return -EINVAL;
			idx = match_string(axis_names, ARRAY_SIZE(axis_names), name);
			if (idx < 0 || pad->axis[idx].adc)
				return -EINVAL;
		} else {
			idx = i;
			name = axis_names[i];
			if (of_property_match_string(np, "io-channel-names", name) < 0)
				continue;
		}
		axis = &pad->axis[idx];
		axis->adc = shared ?: devm_iio_channel_get(dev, name);
		if (IS_ERR(axis->adc))
			return PTR_ERR(axis->adc);
		axis->selector = i;
		snprintf(prop, sizeof(prop), "invert-abs%s", name);
		axis->invert = of_property_read_bool(np, prop);
	}
	for (i = 0; i < ARRAY_SIZE(axes); i += 2)
		if (!!pad->axis[i].adc != !!pad->axis[i + 1].adc)
			return -EINVAL;
	return setup_axis_calibration(pad);
}

static int setup_key(struct joypad *pad, struct device_node *np)
{
	struct device *dev = pad->dev;
	struct pad_key *key = &pad->keys[pad->nkeys];
	bool gpio = of_property_present(np, "gpios");
	bool adc = of_property_present(np, "adc-channel");
	bool pwm = of_property_present(np, "pwm-channel");
	const char *name;
	u32 range[2];
	int i;

	if (gpio + adc + pwm != 1 || of_property_read_u32(np, "linux,code", &key->code))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(buttons); i++)
		if (buttons[i] == key->code)
			break;
	if (i == ARRAY_SIZE(buttons))
		return -EINVAL;
	for (i = 0; i < pad->nkeys; i++)
		if (key->code == pad->keys[i].code)
			return -EINVAL;
	if (gpio) {
		key->low = 1;
		key->high = 2;
		key->gpio = devm_fwnode_gpiod_get_index(dev, of_fwnode_handle(np),
							NULL, 0, GPIOD_IN, np->name);
		if (IS_ERR(key->gpio))
			return PTR_ERR(key->gpio);
	} else {
		if (of_property_read_string(np, adc ? "adc-channel" : "pwm-channel", &name) ||
		    of_property_read_u32_array(np, adc ? "range-mv" : "duty-permille",
					       range, 2) || range[0] >= range[1])
			return -EINVAL;
		key->low = range[0];
		key->high = range[1];
		key->channel = name;
		for (i = 0; i < pad->nkeys; i++) {
			struct pad_key *prev = &pad->keys[i];

			if (!prev->channel || !!prev->adc != adc ||
			    strcmp(prev->channel, name))
				continue;
			if (key->low < prev->high && prev->low < key->high)
				return -EINVAL;
			key->source = prev->source ?: prev;
			key->adc = prev->adc;
			key->pwm = prev->pwm;
		}
		if (pwm && (range[1] > 1001 || !strcmp(name, "rumble")))
			return -EINVAL;
		if (key->source) {
			pad->nkeys++;
			return 0;
		}
		if (adc) {
			key->adc = devm_iio_channel_get(dev, name);
			if (IS_ERR(key->adc))
				return PTR_ERR(key->adc);
		} else {
			key->pwm = devm_pwm_get(dev, name);
			if (IS_ERR(key->pwm))
				return PTR_ERR(key->pwm);
			if (!key->pwm->chip->ops->capture)
				return -EOPNOTSUPP;
		}
	}
	pad->nkeys++;
	return 0;
}

static void unregister_mode(void *data)
{
	input_unregister_handler(data);
}

static int pad_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_descs *enable;
	struct device_node *child;
	struct input_dev *input;
	struct joypad *pad;
	bool forward = device_property_read_bool(dev, "forward-home");
	unsigned int count = of_get_available_child_count(dev->of_node);
	u32 interval = 10;
	int ret, i;

	if (count > ARRAY_SIZE(buttons))
		return -EINVAL;
	pad = devm_kzalloc(dev, struct_size(pad, keys, count), GFP_KERNEL);
	if (!pad)
		return -ENOMEM;
	pad->dev = dev;
	mutex_init(&pad->frame_lock);
	platform_set_drvdata(pdev, pad);
	device_property_read_u32(dev, "poll-interval", &interval);
	if (!interval || interval > 1000)
		return -EINVAL;

	/* Reset both serial controllers before enabling their RX ports. */
	enable = devm_gpiod_get_array_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(enable))
		return dev_err_probe(dev, PTR_ERR(enable), "cannot request controller enables\n");
	if (enable) {
		usleep_range(10000, 12000);
		for (i = 0; i < enable->ndescs; i++)
			gpiod_set_value_cansleep(enable->desc[i], 1);
	}

	ret = setup_sticks(pad);
	if (ret)
		return dev_err_probe(dev, ret, "invalid stick configuration\n");
	pad->switchable_dpad = device_property_read_bool(dev, "darsos,switchable-dpad");
	if (device_property_read_bool(dev, "darsos,serial-left-stick"))
		pad->serial_axes = 2;
	if (device_property_read_bool(dev, "darsos,serial-dual-stick")) {
		if (pad->serial_axes)
			return -EINVAL;
		pad->serial_axes = ARRAY_SIZE(axes);
	}
	if (pad->serial_axes && (pad->axis[0].adc || pad->axis[2].adc ||
				 pad->switchable_dpad))
		return -EINVAL;
	if (pad->switchable_dpad) {
		if (pad->axis[0].adc)
			return dev_err_probe(dev, -EINVAL, "left stick already wired\n");
		ret = devm_device_add_groups(dev, dpad_groups);
		if (ret)
			return ret;
	}
	for_each_available_child_of_node(dev->of_node, child) {
		ret = setup_key(pad, child);
		if (!ret && forward && pad->keys[pad->nkeys - 1].code == BTN_MODE)
			ret = -EINVAL;
		if (ret) {
			dev_err_probe(dev, ret, "cannot configure %pOF\n", child);
			of_node_put(child);
			return ret;
		}
	}
	ret = setup_motor(pad);
	if (ret)
		return dev_err_probe(dev, ret, "cannot configure motor\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	pad->input = input;
	input_set_drvdata(input, pad);
	input->name = "darsos_gamepad";
	input->phys = DRV_NAME "/input0";
	input->id.bustype = BUS_HOST;
	input->id.vendor = 0x0133;
	input->id.product = 0x1188;
	input->open = pad_open;
	for (i = 0; i < ARRAY_SIZE(buttons); i++)
		input_set_capability(input, EV_KEY, buttons[i]);
	for (i = 0; i < (pad->serial_axes ?: ARRAY_SIZE(axes)); i++)
		input_set_abs_params(input, axes[i], -32768, 32767, 128, 2500);
	if (pad->motor || pad->pwm) {
		input_set_capability(input, EV_FF, FF_RUMBLE);
		ret = input_ff_create_memless(input, pad, play_effect);
		if (ret)
			return ret;
	}
	if (pad->serial_axes || pad->nkeys || pad->axis[0].adc || pad->axis[2].adc) {
		ret = input_setup_polling(input, pad_poll);
		if (ret)
			return ret;
		input_set_poll_interval(input, interval);
	}
	ret = input_register_device(input);
	if (ret || !forward)
		return ret;
	pad->mode = joypad_mode_handler;
	pad->mode.private = pad;
	ret = input_register_handler(&pad->mode);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, unregister_mode, &pad->mode);
}

static int pad_suspend(struct device *dev)
{
	struct joypad *pad = dev_get_drvdata(dev);

	if (pad->motor || pad->pwm)
		stop_motor(pad);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pad_pm, pad_suspend, NULL);

static const struct of_device_id pad_match[] = {
	{ .compatible = DRV_NAME },
	{}
};
MODULE_DEVICE_TABLE(of, pad_match);

static struct platform_driver pad_driver = {
	.probe = pad_probe,
	.driver = {
		.name = DRV_NAME,
		.of_match_table = pad_match,
		.pm = pm_sleep_ptr(&pad_pm),
	},
};

#if IS_REACHABLE(CONFIG_SERIAL_DEV_BUS)
/* Split controllers send key and axis snapshots. A stick MCU supplies axes only. */
struct pad_port {
	struct joypad *pad;
	const struct pad_protocol *protocol;
	bool right;
	struct serdev_device *serdev;
	struct delayed_work init_work;
	struct completion reply;
	u8 request[6];
	bool streaming;
	bool invert[ARRAY_SIZE(axes)];
	u8 frame[20];
	u16 center[2];
	u16 center_sum[2];
	u8 center_samples[2];
	unsigned int used;
};

struct pad_protocol {
	u8 frame_len;
	u8 end_index;
	u8 key_bytes;
	u8 axis_offset[2];
	bool axis_le;
	s8 key_bits[2][ARRAY_SIZE(buttons)];
	int (*stick_axis)(struct pad_port *port, int axis, int raw);
};

static int scale_stick_axis(int delta, int deadzone, int travel)
{
	int value;

	if (abs(delta) <= deadzone)
		return 0;

	value = (min(abs(delta), travel) - deadzone) * 32767 /
		(travel - deadzone);
	return delta < 0 ? -value : value;
}

/* Both axes count down towards the right and downwards. */
static int descending_stick_axis(struct pad_port *port, int axis, int raw)
{
	if (!port->center[axis])
		port->center[axis] = abs(raw - 2048) <= 192 ? raw : 2048;
	return scale_stick_axis(port->center[axis] - raw, 96, 1024);
}

/* Axes count up towards the right and upwards. Neutral can be
 * nearly 400 ADC counts off midscale. Wait for a stable cluster on each
 * axis so moving through centre at power-on does not set a new origin.
 */
static int calibrated_stick_axis(struct pad_port *port, int axis, int raw)
{
	int center = port->center[axis];

	if (!center) {
		int n = port->center_samples[axis];
		int sum = port->center_sum[axis];

		if (abs(raw - 2048) > 512) {
			port->center_samples[axis] = 0;
			port->center_sum[axis] = 0;
			center = 2048;
		} else {
			if (n && abs(raw - sum / n) > 48) {
				n = 0;
				sum = 0;
			}
			port->center_sum[axis] = sum + raw;
			port->center_samples[axis] = n + 1;
			if (n + 1 == 8)
				port->center[axis] = DIV_ROUND_CLOSEST(sum + raw, 8);
			return 0;
		}
	}

	/* The shorter half-strokes reach about 1670 counts from neutral. */
	return scale_stick_axis(axis ? center - raw : raw - center, 144, 1664);
}

static const struct pad_protocol protocol_8byte = {
	.frame_len = 8,
	.end_index = 7,
	.key_bytes = 1,
	.axis_offset = { 3, 3 },
	.axis_le = false,
	.key_bits = {
		{ -1, -1, -1, -1, 0, -1, 1, -1, -1, -1, 7, -1, -1, 2, 5, 3, 4, -1 },
		/* Right UART: B (south) is bit 5, A (east) is bit 4. */
		{ 5, 4, 2, 3, -1, 0, -1, 1, 6, 7, -1, -1, -1, -1, -1, -1, -1, -1 },
	},
	.stick_axis = descending_stick_axis,
};

static const struct pad_protocol protocol_20byte = {
	.frame_len = 20,
	.end_index = 18, /* One more byte follows the end marker. */
	.key_bytes = 3,
	.axis_offset = { 6, 10 },
	.axis_le = true,
	.key_bits = {
		{ -1, -1, -1, -1, 10, -1, 12, -1, -1, -1, 16, 14, -1, 4, 5, 6, 7, -1 },
		{ 0, 8, 1, 9, -1, 11, -1, 13, 2, 3, -1, -1, 15, -1, -1, -1, -1, -1 },
	},
	.stick_axis = calibrated_stick_axis,
};

static void report_frame(struct pad_port *port)
{
	const struct pad_protocol *protocol = port->protocol;
	const s8 *map = protocol->key_bits[port->right];
	struct input_dev *input = port->pad->input;
	const u8 *p = port->frame;
	unsigned int mask = 0;
	int i, off, raw;

	for (i = 0; i < protocol->key_bytes; i++)
		mask |= (unsigned int)p[2 + i] << (8 * i);
	mutex_lock(&port->pad->frame_lock);
	for (i = 0; i < ARRAY_SIZE(buttons); i++)
		if (map[i] >= 0)
			input_report_key(input, buttons[i], !!(mask & BIT(map[i])));
	for (i = 0; i < 2; i++) {
		off = protocol->axis_offset[port->right] + 2 * i;
		raw = protocol->axis_le ? get_unaligned_le16(p + off) :
					 get_unaligned_be16(p + off);
		if (raw <= 4095)
			input_report_abs(input, axes[2 * port->right + i],
					 protocol->stick_axis(port, i, raw));
	}
	input_sync(input);
	mutex_unlock(&port->pad->frame_lock);
}

static int pad_receive(struct serdev_device *serdev, const u8 *data, size_t count)
{
	struct pad_port *port = serdev_device_get_drvdata(serdev);
	unsigned int len = port->protocol->frame_len;
	unsigned int end = port->protocol->end_index;
	size_t i;
	u8 *next;

	for (i = 0; i < count; i++) {
		if (!port->used && data[i] != 0xff)
			continue;
		port->frame[port->used++] = data[i];
		if (port->used < len)
			continue;
		if (port->frame[end] == 0xfe) {
			report_frame(port);
			port->used = 0;
			continue;
		}
		next = memchr(port->frame + 1, 0xff, len - 1);
		port->used = next ? len - (next - port->frame) : 0;
		if (next)
			memmove(port->frame, next, port->used);
	}
	return count;
}

static const struct serdev_device_ops port_ops = {
	.receive_buf = pad_receive,
};

/* UDT serial sticks use a request/reply followed by periodic snapshots.
 * Keep the GPIO poller as the sole writer of input frames.
 */
static const struct pad_protocol udt_stick = { .frame_len = 8 };

static void udt_frame(struct pad_port *port)
{
	struct joypad *pad = port->pad;
	const u8 *f = port->frame;
	int i;

	if (!READ_ONCE(port->streaming)) {
		for (i = 0; i < 3; i++)
			if (f[3 + i] != (u8)((port->request[3 + i] + i + 1) ^ 0x5a ^ f[6]))
				return;
		complete(&port->reply);
		return;
	}

	mutex_lock(&pad->frame_lock);
	for (i = 0; i < pad->serial_axes; i++) {
		int delta = (int)f[3 + i] - 128;

		pad->serial_xy[i] = scale_stick_axis(port->invert[i] ? -delta : delta,
						     10, 80);
	}
	pad->serial_deadline = jiffies + msecs_to_jiffies(200);
	mutex_unlock(&pad->frame_lock);
}

static int udt_receive(struct serdev_device *serdev, const u8 *data, size_t count)
{
	struct pad_port *port = serdev_device_get_drvdata(serdev);
	static const u8 header[] = { 0xa7, 0x10, 0 };
	size_t i;

	for (i = 0; i < count; i++) {
		u8 byte = data[i];

		if (port->used < sizeof(header) && byte != header[port->used]) {
			port->used = 0;
			if (byte == header[0])
				port->frame[port->used++] = byte;
			continue;
		}
		port->frame[port->used++] = byte;
		if (port->used == udt_stick.frame_len) {
			if (!byte)
				udt_frame(port);
			port->used = byte == header[0];
		}
	}
	return count;
}

static const struct serdev_device_ops udt_ops = {
	.receive_buf = udt_receive,
	.write_wakeup = serdev_device_write_wakeup,
};

static void udt_start(struct work_struct *work)
{
	struct pad_port *port = container_of(to_delayed_work(work),
					     struct pad_port, init_work);
	static const u8 start[] = { 0xa6, 1, 1, 1, 1, 1 };
	struct serdev_device *serdev = port->serdev;
	unsigned long timeout = msecs_to_jiffies(300);
	int ret;

	/* A powered MCU may continue streaming across suspend. */
	mutex_lock(&port->pad->frame_lock);
	if (READ_ONCE(port->streaming) &&
	    time_before(jiffies, port->pad->serial_deadline)) {
		mutex_unlock(&port->pad->frame_lock);
		return;
	}
	mutex_unlock(&port->pad->frame_lock);
	WRITE_ONCE(port->streaming, false);
	reinit_completion(&port->reply);
	ret = serdev_device_write(serdev, port->request, sizeof(port->request), timeout);
	if (ret != sizeof(port->request) ||
	    !wait_for_completion_timeout(&port->reply, timeout)) {
		dev_warn(&serdev->dev, "no valid stick reply (%d)\n", ret);
		return;
	}
	msleep(100);
	ret = serdev_device_write(serdev, start, sizeof(start), timeout);
	if (ret == sizeof(start))
		WRITE_ONCE(port->streaming, true);
	else
		dev_warn(&serdev->dev, "stick start failed (%d)\n", ret);
}

static void udt_stop(void *data)
{
	struct pad_port *port = data;

	cancel_delayed_work_sync(&port->init_work);
}

static int port_suspend(struct device *dev)
{
	struct pad_port *port = dev_get_drvdata(dev);

	if (port->protocol == &udt_stick)
		udt_stop(port);
	return 0;
}

static int port_resume(struct device *dev)
{
	struct pad_port *port = dev_get_drvdata(dev);

	if (port->protocol == &udt_stick)
		schedule_delayed_work(&port->init_work, msecs_to_jiffies(350));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(port_pm, port_suspend, port_resume);

static int port_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct platform_device *parent;
	struct device_node *np;
	struct pad_port *port;
	int ret;

	port = devm_kzalloc(dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;
	port->protocol = device_get_match_data(dev);
	if (!port->protocol)
		return -ENODEV;
	np = of_parse_phandle(dev->of_node, "joypad", 0);
	if (!np)
		return -EINVAL;
	parent = of_find_device_by_node(np);
	of_node_put(np);
	if (!parent)
		return -EPROBE_DEFER;
	/* Close both UARTs before the shared input device can disappear. */
	device_lock(&parent->dev);
	if (!platform_get_drvdata(parent)) {
		ret = -EPROBE_DEFER;
	} else if (parent->dev.driver != &pad_driver.driver) {
		ret = -EINVAL;
	} else if (!device_link_add(dev, &parent->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		ret = -EINVAL;
	} else {
		port->pad = platform_get_drvdata(parent);
		ret = 0;
	}
	device_unlock(&parent->dev);
	put_device(&parent->dev);
	if (ret)
		return ret;

	port->right = device_property_read_bool(dev, "right-half");
	serdev_device_set_drvdata(serdev, port);
	if (port->protocol == &udt_stick) {
		if (!port->pad->serial_axes)
			return -EINVAL;
		port->serdev = serdev;
		port->invert[0] = device_property_read_bool(dev, "invert-x");
		port->invert[1] = device_property_read_bool(dev, "invert-y");
		port->invert[2] = device_property_read_bool(dev, "invert-rx");
		port->invert[3] = device_property_read_bool(dev, "invert-ry");
		port->request[0] = 0xa6;
		port->request[1] = 1;
		get_random_bytes(port->request + 3, 3);
		init_completion(&port->reply);
		INIT_DELAYED_WORK(&port->init_work, udt_start);
		serdev_device_set_client_ops(serdev, &udt_ops);
	} else {
		serdev_device_set_client_ops(serdev, &port_ops);
	}
	ret = devm_serdev_device_open(dev, serdev);
	if (ret)
		return ret;
	serdev_device_set_flow_control(serdev, false);
	if (port->protocol == &udt_stick) {
		if (!serdev_device_set_baudrate(serdev, 9600))
			return -EIO;
		ret = devm_add_action_or_reset(dev, udt_stop, port);
		if (!ret)
			schedule_delayed_work(&port->init_work, msecs_to_jiffies(250));
		return ret;
	}
	return serdev_device_set_baudrate(serdev, 19200) ? 0 : -EIO;
}

static const struct of_device_id port_match[] = {
	{ .compatible = "udt,uart-stick", .data = &udt_stick },
	{ .compatible = "trimui,tsp-pad", .data = &protocol_8byte },
	{ .compatible = "trimui,tsps-pad", .data = &protocol_20byte },
	{}
};
MODULE_DEVICE_TABLE(of, port_match);

static struct serdev_device_driver port_driver = {
	.probe = port_probe,
	.driver = {
		.name = DRV_NAME "-uart",
		.of_match_table = port_match,
		.pm = pm_sleep_ptr(&port_pm),
	},
};

static int __init pad_init(void)
{
	int ret = platform_driver_register(&pad_driver);

	if (ret)
		return ret;
	ret = serdev_device_driver_register(&port_driver);
	if (ret)
		platform_driver_unregister(&pad_driver);
	return ret;
}
module_init(pad_init);

static void __exit pad_exit(void)
{
	serdev_device_driver_unregister(&port_driver);
	platform_driver_unregister(&pad_driver);
}
module_exit(pad_exit);
#else
module_platform_driver(pad_driver);
#endif

MODULE_DESCRIPTION("dArsOS handheld joypad");
MODULE_LICENSE("GPL");
