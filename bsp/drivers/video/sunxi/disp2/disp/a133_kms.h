/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A133_KMS_H
#define A133_KMS_H

#include <linux/types.h>

struct device;
struct a133_panel;

#ifdef CONFIG_AW_DISP2_A133_KMS
/* Native panel geometry, shared by boot-logo handoff and the KMS client. */
struct a133_panel {
	u32 x, y, ht, vt, hbp, vbp, hspw, vspw, mhz;
	u32 width_mm, height_mm;
	bool rotate;
};

#ifdef CONFIG_AW_DISP2_A133_KMS_ONLY
bool de_rtmx_a133_exclusive(void);
void a133_reclaim_logo(u32 scanout);
int a133_disp_set(u32 addr, u16 width, u16 height);
#else
/* The optional fbdev coexistence path only handles two VGA pages. */
#define A133_LEGACY_WIDTH 640
#define A133_LEGACY_HEIGHT 480
#define A133_LEGACY_PAGE_SIZE (A133_LEGACY_WIDTH * A133_LEGACY_HEIGHT * 4)
int a133_disp_set(u32 addr);
u32 a133_fb_base(void);
#endif
void a133_kms_release(void);
int a133_kms_init(struct device *dev, const struct a133_panel *panel);
void a133_kms_vblank(void);
void a133_kms_stage(void);
void a133_kms_exit(void);
int a133_kms_suspend(void);
int a133_kms_resume(void);
bool de_rtmx_a133_readback(u32 *addr);
#endif

#endif
