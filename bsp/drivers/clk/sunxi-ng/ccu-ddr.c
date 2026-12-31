/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright(c) 2020 - 2023 Allwinner Technology Co.,Ltd. All rights reserved. */
/*
 * Allwinner DDR Clock driver.
 *
 * Copyright (C) 2020 Allwinner Technology, Inc.
 *	fanqinghua <fanqinghua@allwinnertech.com>
 *
 * Implementation of ddr clock source driver.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <sunxi-log.h>
#include <linux/module.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/slab.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/regmap.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <sunxi-ddr.h>
#include <sunxi-sip.h>

#define DRIVER_NAME	"DDR-Clock-Driver"

struct sunxi_ddrclk_plat_data {
	unsigned int dram_clk_reg_offset;
	unsigned int div_shift;
	unsigned int div_width;
	/* the freq factor about ddrc and memory die, 1:2 or 1:4*/
	unsigned int factor;
};

/*
 * PLL_DDR / (DIV + 1) = DDR_CLK;
 * DDR_PHY_CLK = DDR_CLK * 2;
 * DDR_PHY_IO_CLK = DDR_CLK * 4;
 * So (DIV + 1) = PLL_DDR / (DDR_PHY_CLK / 2);
 * So (DIV + 1) = (PLL_DDR / DDR_PHY_CLK) * 2;
 * The freq in opp table is DDR_PHY_CLK.
 */

struct sunxi_ddrclk {
	struct device *dev;
	void __iomem	*ccmu_base;
	unsigned int	dram_clk;
	unsigned int	dram_div;
	bool		powkiddy_ddr3;
	bool		brick_lpddr3;
	bool		tsp_lpddr4;
	bool		tsps_dfs8;
	void __iomem	*tsps_cmd;
	void __iomem	*tsps_dfimisc;
	bool		tsp_failed;
	bool		dfs8;
	struct clk_hw	hw;
	struct mutex  ddrfreq_lock;
	const struct sunxi_ddrclk_plat_data *plat_data;
	spinlock_t      lock;
};

#define to_sunxi_ddrclk_hw(_hw) container_of(_hw, struct sunxi_ddrclk, hw)

/* V20/V90S firmware protocol. Boot0 still trains its original four
 * dividers. Indices 4..7 are requests to stage and calibrate a new timing. */
static bool brick_dfs8;
module_param(brick_dfs8, bool, 0444);
/* Both Smart Pro SCP builds use the same Boot0 handoff. Require the
 * matching firmware profile explicitly, even for the four trained slots.
 */
static unsigned int tsp_dfs;
module_param(tsp_dfs, uint, 0444);
MODULE_PARM_DESC(tsp_dfs, "Smart Pro LPDDR4 SCP profile (4 or 8, default fixed)");
static bool v20_dfs8;
/* Keep existing V20 bootargs working. */
module_param(v20_dfs8, bool, 0444);
module_param_named(powkiddy_dfs8, v20_dfs8, bool, 0444);
static const struct a133_slot {
	unsigned long hz;
	unsigned int id;
} v20_rates[] = {
	{ 316800000, 6 }, { 352000000, 5 }, { 396000000, 3 },
	{ 452571428, 4 }, { 480000000, 7 }, { 528000000, 2 },
	{ 633600000, 1 }, { 792000000, 0 },
};

/* Brick reuses PHY slot 3 for /7 through /11. The SCP stages the
 * requested controller timing on the inactive bank before switching.
 */
#define BRICK_PLL_HZ 1536000000UL
#define BRICK_RATE(div) (BRICK_PLL_HZ * 2 / (div))
static const struct a133_slot brick_rates[] = {
	{ BRICK_RATE(11), 7 }, { BRICK_RATE(10), 6 }, { BRICK_RATE(9), 5 },
	{ BRICK_RATE(8), 3 }, { BRICK_RATE(7), 4 }, { BRICK_RATE(6), 2 },
	{ BRICK_RATE(5), 1 }, { BRICK_RATE(4), 0 },
};

/* As on Brick, IDs 0..3 select /4, /5, /6, /8 and the SCP stages
 * /7, /9, /10, /11 in slot 3. All eight use PLL_DDR, never PERI1.
 */
#define TSP_PLL_HZ 1584000000UL
#define TSP_RATE(div) (TSP_PLL_HZ * 2 / (div))
static const struct a133_slot tsp_rates[] = {
	{ TSP_RATE(11), 7 }, { TSP_RATE(10), 6 }, { TSP_RATE(9), 5 },
	{ TSP_RATE(8), 3 }, { TSP_RATE(7), 4 }, { TSP_RATE(6), 2 },
	{ TSP_RATE(5), 1 }, { TSP_RATE(4), 0 },
};

/* TSPS physical slots 0..3 use /4, /5, /6, /10. The other request
 * IDs follow the Boot0 training order and share physical slot 3.
 */
#define TSPS_PLL_HZ 2400000000UL
#define TSPS_RATE(div) (TSPS_PLL_HZ * 2 / (div))
static const struct a133_slot tsps_rates[] = {
	{ TSPS_RATE(18), 7 }, { TSPS_RATE(15), 4 }, { TSPS_RATE(12), 5 },
	{ TSPS_RATE(10), 3 }, { TSPS_RATE(8), 6 }, { TSPS_RATE(6), 2 },
	{ TSPS_RATE(5), 1 }, { TSPS_RATE(4), 0 },
};

static const struct a133_slot *dfs_slot(struct sunxi_ddrclk *ddrclk, unsigned long rate)
{
	const struct a133_slot *rates = v20_rates;
	unsigned int i;

	BUILD_BUG_ON(ARRAY_SIZE(brick_rates) != ARRAY_SIZE(v20_rates));
	BUILD_BUG_ON(ARRAY_SIZE(tsp_rates) != ARRAY_SIZE(v20_rates));
	BUILD_BUG_ON(ARRAY_SIZE(tsps_rates) != ARRAY_SIZE(v20_rates));
	if (ddrclk->tsps_dfs8)
		rates = tsps_rates;
	else if (ddrclk->brick_lpddr3)
		rates = brick_rates;
	else if (ddrclk->tsp_lpddr4)
		rates = tsp_rates;

	for (i = 0; i + 1 < ARRAY_SIZE(v20_rates); ++i)
		if (rate <= rates[i].hz)
			break;
	return rates + i;
}

static int dbg_enable;
module_param_named(dbg_level, dbg_enable, int, 0644);

#define DBG(args...) \
	do { \
		if (dbg_enable) { \
			sunxi_info(NULL, args); \
		} \
	} while (0)

static inline int set_ddrfreq(struct sunxi_ddrclk *ddrclk, unsigned int freq_id)
{
	int result;

	result = invoke_scp_fn_smc(ARM_SVC_SUNXI_DDRFREQ, freq_id, 0, 0);

	return result;
}

/* Stock SCP emits the full controller address 0x031301b0. The paired
 * SCP writes the equivalent short address 0x101b0 after completion.
 * Wait for the script, slot and actual divider together to distinguish
 * completed changes from temporary intermediate states.
 */
static bool tsps_complete(struct sunxi_ddrclk *d, unsigned int slot, u32 divider)
{
	return readl(d->tsps_cmd) == 0x101b0 &&
	       readl(d->tsps_cmd + 4) == (slot << 8) &&
	       (readl(d->tsps_dfimisc) & GENMASK(9, 8)) == (slot << 8) &&
	       (readl(d->ccmu_base + 0x800) & 0x0300001f) == divider;
}

static bool tsps_handshake(struct sunxi_ddrclk *d)
{
	bool ready;
	int ret;

	d->tsps_cmd = devm_ioremap(d->dev, 0x031218a0, 8);
	d->tsps_dfimisc = devm_ioremap(d->dev, 0x031301b0, 4);
	if (!d->tsps_cmd || !d->tsps_dfimisc ||
	    (readl(d->ccmu_base + 0x800) & 0x0300001f) != 3)
		return false;
	/* Probe physical slot 2 (800 MHz), then return to 1200 MHz. */
	set_ddrfreq(d, 2);
	ret = read_poll_timeout(tsps_complete, ready, ready, 100, 50000, false, d, 2, 5);
	set_ddrfreq(d, 0);
	return !read_poll_timeout(tsps_complete, ready, ready, 100, 50000, false, d, 0, 3) &&
	       !ret;
}

static unsigned long sunxi_ddr_clk_recalc_rate(struct clk_hw *hw,
					       unsigned long parent_rate)
{
	struct sunxi_ddrclk *ddrclk = to_sunxi_ddrclk_hw(hw);
	const struct sunxi_ddrclk_plat_data *plat_data = ddrclk->plat_data;
	unsigned int reg_val, div;
	unsigned long rate = parent_rate << plat_data->factor;

	reg_val = readl_relaxed(ddrclk->ccmu_base + plat_data->dram_clk_reg_offset);

	if (ddrclk->dfs8 && ddrclk->powkiddy_ddr3 && (reg_val & GENMASK(25, 24)) == BIT(24))
		rate = 2400000000UL; /* PERI1(2X) times the A133 PHY factor */

	div = (reg_val >> plat_data->div_shift) & GENMASK(plat_data->div_width - 1, 0);
	rate /= (div + 1);

	return rate;
}

static long sunxi_ddr_clk_round_rate(struct clk_hw *hw,
				     unsigned long target_rate,
				     unsigned long *prate)
{
	struct sunxi_ddrclk *ddrclk = to_sunxi_ddrclk_hw(hw);
	const struct sunxi_ddrclk_plat_data *plat_data = ddrclk->plat_data;
	unsigned int dram_div = ddrclk->dram_div;
	unsigned long rate = *prate << plat_data->factor;

	if (ddrclk->dfs8 || ddrclk->tsps_dfs8)
		return dfs_slot(ddrclk, target_rate)->hz;

	if ((dram_div & 0x1f) == 0x3) {
		if (target_rate <= rate / (((dram_div >> 24) & 0x1f) + 1))
			return rate / (((dram_div >> 24) & 0x1f) + 1);
		else if (target_rate <= rate / (((dram_div >> 16) & 0x1f) + 1))
			return rate / (((dram_div >> 16) & 0x1f) + 1);
		else if (target_rate <= rate / (((dram_div >> 8) & 0x1f) + 1))
			return rate / (((dram_div >> 8) & 0x1f) + 1);
		else
			return rate / ((dram_div & 0x1f) + 1);
	} else {
		if (target_rate <= rate / (((dram_div >> 24) & 0x1f) + 1))
			return rate / (((dram_div >> 24) & 0x1f) + 1);
		else if (target_rate <= rate / (((dram_div >> 16) & 0x1f) + 1))
			return rate / (((dram_div >> 16) & 0x1f) + 1);
		else if (target_rate <= rate / (((dram_div >> 8) & 0x1f) + 1))
			return rate / (((dram_div >> 8) & 0x1f) + 1);
		else if (target_rate <= rate / ((dram_div & 0x1f) + 1))
			return rate / ((dram_div & 0x1f) + 1);
		else if (target_rate <= rate / 7)
			return rate / 7;
		else if (target_rate <= rate / 6)
			return rate / 6;
		else if (target_rate <= rate / 5)
			return rate / 5;
		else
			return rate / 4;
	}
}

static int sunxi_ddr_clk_set_rate(struct clk_hw *hw, unsigned long drate,
				  unsigned long prate)
{
	struct sunxi_ddrclk *ddrclk = to_sunxi_ddrclk_hw(hw);
	const struct sunxi_ddrclk_plat_data *plat_data = ddrclk->plat_data;
	unsigned int dram_div = ddrclk->dram_div;
	unsigned long rate = prate << plat_data->factor;
	unsigned int freq_id;
	int ret = 0;

	if (ddrclk->dfs8 || ddrclk->tsps_dfs8) {
		const struct a133_slot *slot = dfs_slot(ddrclk, drate);

		if (slot->hz != drate ||
		    prate != (ddrclk->tsps_dfs8 ? TSPS_PLL_HZ :
			      ddrclk->brick_lpddr3 ? BRICK_PLL_HZ : TSP_PLL_HZ))
			return -EINVAL;
		freq_id = 0x80 | slot->id;
	} else if ((dram_div & 0x1f) == 0x3) {
		if (drate <= rate / (((dram_div >> 24) & 0x1f) + 1))
			freq_id = 3;
		else if (drate <= rate / (((dram_div >> 16) & 0x1f) + 1))
			freq_id = 2;
		else if (drate <= rate / (((dram_div >> 8) & 0x1f) + 1))
			freq_id = 1;
		else
			freq_id = 0;
	} else {
		if (drate <= rate / (((dram_div >> 24) & 0x1f) + 1))
			freq_id = 7;
		else if (drate <= rate / (((dram_div >> 16) & 0x1f) + 1))
			freq_id = 6;
		else if (drate <= rate / (((dram_div >> 8) & 0x1f) + 1))
			freq_id = 5;
		else if (drate <= rate / ((dram_div & 0x1f) + 1))
			freq_id = 4;
		else if (drate <= rate / 7)
			freq_id = 3;
		else if (drate <= rate / 6)
			freq_id = 2;
		else if (drate <= rate / 5)
			freq_id = 1;
		else
			freq_id = 0;
	}
	DBG("drate:%ldM\n", drate / 1000000);
	mutex_lock(&ddrclk->ddrfreq_lock);
	if (ddrclk->tsps_dfs8) {
		/* All four additional rates share bank 3 with 480 MHz. */
		static const u8 banks[] = { 0, 1, 2, 3, 3, 3, 3, 3 };
		unsigned int slot = banks[freq_id & 7];
		bool ready;

		if (ddrclk->tsp_failed ||
		    (readl(ddrclk->ccmu_base + 0x800) & GENMASK(25, 24))) {
			ret = -EIO;
			goto out;
		}
		set_ddrfreq(ddrclk, freq_id);
		ret = read_poll_timeout(tsps_complete, ready, ready, 100, 50000, false,
					ddrclk, slot, DIV_ROUND_CLOSEST(rate, drate) - 1);
		if (ret) {
			ddrclk->tsp_failed = true;
			dev_err(ddrclk->dev, "TSPS DMC timeout request=%#x bank=%u reg=%#x cmd=%#x/%#x\n",
				freq_id, slot, readl(ddrclk->ccmu_base + 0x800),
				readl(ddrclk->tsps_cmd), readl(ddrclk->tsps_cmd + 4));
		} else {
			ddrclk->dram_clk = drate;
		}
		goto out;
	}
	if (ddrclk->tsp_lpddr4 &&
	    (ddrclk->tsp_failed || prate != TSP_PLL_HZ ||
	     (readl(ddrclk->ccmu_base + plat_data->dram_clk_reg_offset) & GENMASK(25, 24)))) {
		ret = -EIO;
		goto out;
	}
	set_ddrfreq(ddrclk, freq_id);
	if (ddrclk->powkiddy_ddr3 || ddrclk->brick_lpddr3 || ddrclk->tsp_lpddr4) {
		/* The A133 monitor posts 0x96 asynchronously. Its return byte is not
		 * a completion status. Wait for the hardware divider instead.
		 */
		ret = read_poll_timeout(sunxi_ddr_clk_recalc_rate, rate, rate == drate,
					200, 50000, false, hw, prate);
		if (ret) {
			/* A mismatched Smart Pro SCP can reject extended commands.
			 * Do not queue more requests after an unconfirmed switch.
			 */
			if (ddrclk->tsp_lpddr4)
				ddrclk->tsp_failed = true;
			dev_err_ratelimited(ddrclk->dev,
					    "DDR slot %u timed out, got %lu Hz\n",
					    freq_id, rate);
		}
	}
	if (!ret)
		ddrclk->dram_clk = drate;
out:
	mutex_unlock(&ddrclk->ddrfreq_lock);

	return ret;
}

/* Without a firmware divider table there are no valid DFS IDs. */
static const struct clk_ops sunxi_ddrclk_fixed_ops = {
	.recalc_rate = sunxi_ddr_clk_recalc_rate,
};

const struct clk_ops sunxi_ddrclk_ops = {
	.recalc_rate = sunxi_ddr_clk_recalc_rate,
	.round_rate = sunxi_ddr_clk_round_rate,
	.set_rate = sunxi_ddr_clk_set_rate,
};

static const struct sunxi_ddrclk_plat_data ddrclk_sun55iw3_data = {
	.dram_clk_reg_offset = 0x800,
	.div_shift = 0,
	.div_width = 5,
	.factor = 1,
};

static const struct sunxi_ddrclk_plat_data ddrclk_sun55iw6_data = {
	.dram_clk_reg_offset = 0xc00,
	.div_shift = 0,
	.div_width = 5,
	.factor = 1,
};

static const struct sunxi_ddrclk_plat_data ddrclk_sun60iw2_data = {
	.dram_clk_reg_offset = 0xc00,
	.div_shift = 0,
	.div_width = 5,
	.factor = 2,
};

static const struct of_device_id clk_ddr_of_match[] = {
	{ .compatible = "allwinner,clock_ddr", .data = &ddrclk_sun55iw3_data},
	{ .compatible = "allwinner,sun55iw6_clock_ddr", .data = &ddrclk_sun55iw6_data},
	{ .compatible = "allwinner,sun60iw2_clock_ddr", .data = &ddrclk_sun60iw2_data},
	{ },
};
MODULE_DEVICE_TABLE(of, clk_ddr_of_match);

static bool a133_dfs_capacity(u32 para2)
{
	/* Boot0 encodes MiB in the high half and dual rank in bit 12. */
	u32 size = para2 & ~BIT(12);

	return size == 0x04000000 || size == 0x08000000 || size == 0x10000000;
}

static bool tsp_dfs_handoff(struct device_node *dram, struct sunxi_ddrclk *ddrclk)
{
	u32 tpr13, type, para1, para2;

	/* Boot0 detects row count, rank count and capacity. Accept only
	 * complete LPDDR4 geometry pairs recognized by the Smart Pro SCP.
	 */
	return (tsp_dfs == 4 || tsp_dfs == 8) &&
	       ddrclk->dram_clk == 792 && ddrclk->dram_div == 0x07050403 &&
	       !of_property_read_u32(dram, "dram_para[01]", &type) && type == 8 &&
	       !of_property_read_u32(dram, "dram_para[06]", &para1) &&
	       !of_property_read_u32(dram, "dram_para[07]", &para2) &&
	       ((para1 == 0x30ea && para2 == 0x04001000) ||
		(para1 == 0x30fa && para2 == 0x04000000) ||
		(para1 == 0x30fa && para2 == 0x08001000) ||
		(para1 == 0x310a && para2 == 0x08000000) ||
		(para1 == 0x310a && para2 == 0x10001000)) &&
	       !of_property_read_u32(dram, "dram_para[30]", &tpr13) && (tpr13 & BIT(2));
}

static bool tsps_dfs_handoff(struct device_node *dram_np, struct sunxi_ddrclk *ddrclk)
{
	u32 tpr13, marker, type, last_div;

	/* The handshake itself requests two real transitions before devfreq
	 * probes. Require Boot0's DFS enable bit even for this initial probe.
	 */
	if (of_property_read_u32(dram_np, "dram_para[30]", &tpr13) &&
	    of_property_read_u32(dram_np, "dram_para30", &tpr13))
		return false;

	return (tpr13 & BIT(2)) &&
	       ddrclk->dram_clk == 1200 && ddrclk->dram_div == 0x09050403 &&
	       !of_property_read_u32(dram_np, "dram_para01", &type) && type == 8 &&
	       !of_property_read_u32(dram_np, "dram_para69", &marker) &&
	       !of_property_read_u32(dram_np, "dram_para77", &last_div) &&
	       marker == 0x44530204 && (last_div & 0x0300001f) == 17;
}

static int ddr_clock_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = pdev->dev.of_node;
	struct device_node *dram_np;
	struct sunxi_ddrclk *ddrclk;
	struct clk_init_data init;
	struct clk *clk, *parent_clk;
	const char *parent_name;
	enum sunxi_ddr_profile profile;
	bool tsps;
	int ret = 0;

	if (!np) {
		sunxi_err(&pdev->dev, "failed to match ddr clock\n");
		return -ENODEV;
	}

	ddrclk = devm_kzalloc(&pdev->dev, sizeof(*ddrclk), GFP_KERNEL);
	if (!ddrclk)
		return -ENOMEM;

	ddrclk->dev = &pdev->dev;
	platform_set_drvdata(pdev, ddrclk);

	mutex_init(&ddrclk->ddrfreq_lock);
	dram_np = of_find_node_by_path("/dram");
	if (!dram_np) {
		sunxi_err(&pdev->dev, "failed to find dram node\n");
		return -ENODEV;
	}

	ret = of_property_read_u32(dram_np, "dram_para[00]", &ddrclk->dram_clk);
	if (ret) {
		ret = of_property_read_u32(dram_np, "dram_para00", &ddrclk->dram_clk);
		if (ret) {
			sunxi_err(&pdev->dev, "failed to find dram_clk\n");
			of_node_put(dram_np);
			return -ENODEV;
		}
	}

	ret = of_property_read_u32(dram_np, "dram_para[24]", &ddrclk->dram_div);
	if (ret) {
		ret = of_property_read_u32(dram_np, "dram_para24", &ddrclk->dram_div);
		if (ret) {
			sunxi_err(&pdev->dev, "failed to find dram_div\n");
			of_node_put(dram_np);
			return -ENODEV;
		}
	}
	profile = sunxi_ddr_profile(np);
	/* A boot argument alone cannot establish the SCP command format.
	 * Keep ordinary BSP divider tables working without the extension.
	 */
	if (profile == SUNXI_DDR_INVALID ||
	    (profile == SUNXI_DDR_LEGACY && IS_ENABLED(CONFIG_ARCH_SUN50IW10) &&
	     (v20_dfs8 || brick_dfs8 || tsp_dfs))) {
		dev_warn(dev, "missing or invalid SCP DFS profile, keeping boot rate\n");
		ddrclk->dram_div = 0;
	}
	tsps = profile == SUNXI_DDR_SUN55IW3_LPDDR4 && tsps_dfs_handoff(dram_np, ddrclk);
	ddrclk->powkiddy_ddr3 = profile == SUNXI_DDR_SUN50IW10_DDR3;
	ddrclk->brick_lpddr3 = profile == SUNXI_DDR_SUN50IW10_LPDDR3;
	ddrclk->tsp_lpddr4 = profile == SUNXI_DDR_SUN50IW10_LPDDR4;
	if (ddrclk->tsp_lpddr4 && !tsp_dfs_handoff(dram_np, ddrclk)) {
		if (tsp_dfs || ddrclk->dram_div)
			dev_warn(dev, "Smart Pro LPDDR4 profile mismatch, keeping boot rate\n");
		ddrclk->dram_div = 0;
	}
	if ((ddrclk->powkiddy_ddr3 || ddrclk->brick_lpddr3) && ddrclk->dram_div) {
		u32 tpr13, type, para2;

		/* The SCP checks the active ranks against the memory controller. */
		if (of_property_read_u32(dram_np, "dram_para[30]", &tpr13) ||
		    of_property_read_u32(dram_np, "dram_para[01]", &type) ||
		    of_property_read_u32(dram_np, "dram_para[07]", &para2) ||
		    !a133_dfs_capacity(para2) ||
		    !(tpr13 & BIT(2)) || type != (ddrclk->brick_lpddr3 ? 7 : 3) ||
		    ddrclk->dram_clk != (ddrclk->brick_lpddr3 ? (brick_dfs8 ? 768 : 672) : 792) ||
		    ddrclk->dram_div != 0x07050403) {
			dev_warn(dev, "unrecognized DRAM DFS handoff, keeping boot rate\n");
			ddrclk->dram_div = 0;
		}
	}
	of_node_put(dram_np);

	ddrclk->ccmu_base = of_iomap(np, 0);
	if (!ddrclk->ccmu_base) {
		sunxi_err(&pdev->dev, "map ccmu failed\n");
		return -ENODEV;
	}

	parent_clk = devm_clk_get(&pdev->dev, "pll_ddr");
	if (IS_ERR(parent_clk)) {
		sunxi_err(&pdev->dev, "clk_get pll_ddr failed\n");
		ret = -ENODEV;
		goto out;
	}

	if (tsps) {
		if (clk_get_rate(parent_clk) == TSPS_PLL_HZ && tsps_handshake(ddrclk)) {
			ddrclk->tsps_dfs8 = true;
			dev_info(dev, "TSPS 8-rate LPDDR4 handshake completed\n");
		} else {
			dev_warn(dev, "TSPS SCP not confirmed, keeping four rates\n");
		}
	}
	if (ddrclk->tsp_lpddr4 && ddrclk->dram_div) {
		if (clk_get_rate(parent_clk) != TSP_PLL_HZ ||
		    (readl(ddrclk->ccmu_base + 0x800) & 0x0300001f) != 3) {
			dev_warn(dev, "unexpected Smart Pro DRAM clock, keeping boot rate\n");
			ddrclk->dram_div = 0;
		} else {
			ddrclk->dfs8 = tsp_dfs == 8;
			dev_info(dev, "Smart Pro %u-rate LPDDR4 profile enabled\n", tsp_dfs);
		}
	}

	if (ddrclk->brick_lpddr3 && ddrclk->dram_div &&
	    (clk_get_rate(parent_clk) != (brick_dfs8 ? BRICK_PLL_HZ : 1344000000UL) ||
	     (readl(ddrclk->ccmu_base + 0x800) & 0x0300001f) != 3)) {
		dev_warn(dev, "unexpected Brick DRAM clock, keeping boot rate\n");
		ddrclk->dram_div = 0;
	}

	if (brick_dfs8 && ddrclk->brick_lpddr3 && ddrclk->dram_div)
		ddrclk->dfs8 = true;

	/* The four physical DDR3 slots also need the trained PLL and /4
	 * boot divider. Validate them here before advertising any rates.
	 */
	if (ddrclk->powkiddy_ddr3 && ddrclk->dram_div &&
	    (clk_get_rate(parent_clk) != 1584000000UL ||
	     (readl(ddrclk->ccmu_base + 0x800) & 0x0300001f) != 3)) {
		dev_warn(dev, "unexpected DDR3 clock, keeping boot rate\n");
		ddrclk->dram_div = 0;
	}

	if (v20_dfs8 && ddrclk->powkiddy_ddr3 && ddrclk->dram_div &&
	    readl(ddrclk->ccmu_base + 0x028) == 0xb9003100 &&
	    readl(ddrclk->ccmu_base + 0x128) == 0xd1303333) {
		ddrclk->dfs8 = true;
		dev_info(dev, "Powkiddy eight-rate DDR3 slot replacement enabled\n");
	}
	parent_name = __clk_get_name(parent_clk);
	if (!parent_name) {
		sunxi_err(&pdev->dev, "get clk name failed\n");
		ret = -ENODEV;
		goto out;
	}

	ddrclk->hw.init = &init;
	init.name = "sdram";
	init.ops = ddrclk->dram_div ? &sunxi_ddrclk_ops : &sunxi_ddrclk_fixed_ops;
	init.parent_names = &parent_name;
	init.num_parents = 1;
	init.flags = CLK_SET_RATE_NO_REPARENT | CLK_GET_RATE_NOCACHE;

	ddrclk->plat_data = of_device_get_match_data(dev);
	clk = devm_clk_register(&pdev->dev, &ddrclk->hw);
	if (IS_ERR(clk)) {
		sunxi_err(&pdev->dev, "clk_register failed\n");
		ret = -ENODEV;
		goto out;
	}

	of_clk_add_provider(np, of_clk_src_simple_get, clk);
	return 0;

out:
	iounmap((char __iomem *)ddrclk->ccmu_base);
	return ret;
}

static int ddr_clock_remove(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;

	of_clk_del_provider(np);
	return 0;
}

static struct platform_driver ddr_clock_driver = {
	.probe   = ddr_clock_probe,
	.remove  = ddr_clock_remove,
	.driver  = {
		.name  = "sunxi-ddrclock",
		.of_match_table = clk_ddr_of_match,
	},
};

module_platform_driver(ddr_clock_driver);
MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Allwinner DDR Clock driver");
MODULE_ALIAS("platform:" DRIVER_NAME);
MODULE_AUTHOR("fanqinghua <fanqinghua@allwinnertech.com>");
MODULE_VERSION("1.0.3");
