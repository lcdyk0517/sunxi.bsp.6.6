// SPDX-License-Identifier: GPL-2.0-only
/* Four lane DSI panel. Board wiring and register pairs live in DT. */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_panel.h>
#include <drm/drm_modes.h>
#include <drm/drm_connector.h>

struct square_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *rst;
	struct regulator *vcc;
	struct drm_display_mode mode;
	const u8 *seq;
	int len;
	bool boot_display;
};

static int square_prepare(struct drm_panel *panel)
{
	struct square_panel *p = container_of(panel, struct square_panel, panel);
	int i, ret;

	ret = regulator_enable(p->vcc);
	if (ret)
		return ret;
	if (p->boot_display) {
		p->boot_display = false;
		dev_info(panel->dev, "retained boot panel, skipping reset and DCS init\n");
		return 0;
	}
	msleep(40);
	gpiod_set_value_cansleep(p->rst, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(p->rst, 1);
	msleep(10);
	gpiod_set_value_cansleep(p->rst, 0);
	msleep(10);
	for (i = 0; i < p->len; i += 2) {
		ret = mipi_dsi_dcs_write_buffer(p->dsi, p->seq + i, 2);
		if (ret < 0)
			goto err;
	}
	ret = mipi_dsi_dcs_exit_sleep_mode(p->dsi);
	if (ret < 0)
		goto err;
	msleep(120);
	ret = mipi_dsi_dcs_set_display_on(p->dsi);
	if (ret < 0)
		goto err;
	msleep(220);
	dev_info(panel->dev, "DSI panel initialized (%d pairs)\n", p->len / 2);
	return 0;
err:
	dev_err(panel->dev, "DSI write at %d failed: %d\n", i / 2, ret);
	gpiod_set_value_cansleep(p->rst, 1);
	regulator_disable(p->vcc);
	return ret;
}

static int square_unprepare(struct drm_panel *panel)
{
	struct square_panel *p = container_of(panel, struct square_panel, panel);

	gpiod_set_value_cansleep(p->rst, 1);
	msleep(20);
	return regulator_disable(p->vcc);
}

static int square_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct square_panel *p = container_of(panel, struct square_panel, panel);
	struct drm_display_mode *m = drm_mode_duplicate(connector->dev, &p->mode);

	if (!m)
		return -ENOMEM;
	m->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(m);
	drm_mode_probed_add(connector, m);
	return 1;
}

static const struct drm_panel_funcs square_funcs = {
	.prepare = square_prepare,
	.unprepare = square_unprepare,
	.get_modes = square_modes,
};

static int square_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct square_panel *p;
	u32 lanes, rate;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dsi = dsi;
	p->boot_display = of_property_read_bool(dev->of_node, "darsos,boot-display-active");
	p->seq = of_get_property(dev->of_node, "darsos,dcs-pairs", &p->len);
	if (!p->seq || !p->len || (p->len & 1) ||
	    of_property_read_u32(dev->of_node, "dsi-lanes", &lanes) || lanes != 4)
		return -EINVAL;
	ret = of_get_drm_panel_display_mode(dev->of_node, &p->mode, NULL);
	if (ret)
		return ret;
	if (p->boot_display &&
	    !of_property_read_u32(dev->of_node, "darsos,handoff-clock-hz", &rate)) {
		u32 front;

		if (rate < 1000)
			return -EINVAL;
		p->mode.clock = DIV_ROUND_CLOSEST(rate, 1000);
		if (!of_property_read_u32(dev->of_node, "darsos,handoff-vfront-porch", &front)) {
			int delta;

			if (!front || front > 255)
				return -EINVAL;
			delta = (int)front - (p->mode.vsync_start - p->mode.vdisplay);
			p->mode.vsync_start += delta;
			p->mode.vsync_end += delta;
			p->mode.vtotal += delta;
		}
	}
	p->vcc = devm_regulator_get(dev, "power");
	if (IS_ERR(p->vcc))
		return dev_err_probe(dev, PTR_ERR(p->vcc), "panel supply\n");
	p->rst = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(p->rst))
		return dev_err_probe(dev, PTR_ERR(p->rst), "panel reset\n");
	ret = gpiod_direction_output(p->rst, 0);
	if (ret)
		return ret;
	dsi->lanes = lanes;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_LPM;
	if (!of_property_read_bool(dev->of_node, "darsos,hs-eotp"))
		dsi->mode_flags |= MIPI_DSI_MODE_NO_EOT_PACKET;
	drm_panel_init(&p->panel, dev, &square_funcs, DRM_MODE_CONNECTOR_DSI);
	ret = drm_panel_of_backlight(&p->panel);
	if (ret)
		return ret;
	mipi_dsi_set_drvdata(dsi, p);
	drm_panel_add(&p->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&p->panel);
	return ret;
}

static void square_remove(struct mipi_dsi_device *dsi)
{
	struct square_panel *p = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&p->panel);
}

static const struct of_device_id square_of_match[] = {
	{ .compatible = "darsos,square720-dsi" },
	{ .compatible = "darsos,a33-dcs-panel" },
	{ }
};
MODULE_DEVICE_TABLE(of, square_of_match);

static struct mipi_dsi_driver square_driver = {
	.driver = { .name = "square720", .of_match_table = square_of_match },
	.probe = square_probe,
	.remove = square_remove,
};
module_mipi_dsi_driver(square_driver);
MODULE_LICENSE("GPL");
