/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef _SUNXI_DDR_H
#define _SUNXI_DDR_H

#include <linux/of.h>

enum sunxi_ddr_profile {
	SUNXI_DDR_LEGACY,
	SUNXI_DDR_SUN50IW10_DDR3,
	SUNXI_DDR_SUN50IW10_LPDDR3,
	SUNXI_DDR_SUN50IW10_LPDDR4,
	SUNXI_DDR_SUN55IW3_LPDDR4,
	SUNXI_DDR_INVALID,
};

/*
 * This property describes the SCP ABI. Only the clock provider can validate
 * the boot handoff and advertise the rates that are safe with that ABI.
 */
static inline enum sunxi_ddr_profile sunxi_ddr_profile(struct device_node *np)
{
	const char *prop = "allwinner,scp-dfs-profile";

	if (!of_property_present(np, prop))
		return SUNXI_DDR_LEGACY;
	if (!of_device_is_compatible(np, "allwinner,clock_ddr") ||
	    of_property_count_strings(np, prop) != 1)
		return SUNXI_DDR_INVALID;

	if (IS_ENABLED(CONFIG_ARCH_SUN50IW10)) {
		if (of_property_match_string(np, prop, "sun50iw10-ddr3-v1") == 0)
			return SUNXI_DDR_SUN50IW10_DDR3;
		if (of_property_match_string(np, prop, "sun50iw10-lpddr3-v1") == 0)
			return SUNXI_DDR_SUN50IW10_LPDDR3;
		if (of_property_match_string(np, prop, "sun50iw10-lpddr4-v1") == 0)
			return SUNXI_DDR_SUN50IW10_LPDDR4;
	}
	if (IS_ENABLED(CONFIG_ARCH_SUN55IW3) &&
	    of_property_match_string(np, prop, "sun55iw3-lpddr4-v1") == 0)
		return SUNXI_DDR_SUN55IW3_LPDDR4;

	return SUNXI_DDR_INVALID;
}

#endif /* _SUNXI_DDR_H */
