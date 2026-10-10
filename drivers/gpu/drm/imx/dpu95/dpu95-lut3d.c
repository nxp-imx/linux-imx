// SPDX-License-Identifier: GPL-2.0+

/*
 * Copyright 2026 NXP
 */

#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include <drm/drm_color_mgmt.h>
#include <drm/drm_mode.h>
#include <drm/drm_property.h>

#include "dpu95.h"

#define STATICCONTROL			0x8
#define CONTROL				0xc
#define  MODE_MASK			0x7
#define  DITH_EN			BIT(3)
#define  ALPHAMASK			BIT(5)
#define  ALPHAINVERT			BIT(6)
#define  IDX_BITS_MASK			0xf00
#define  IDX_BITS(n)			(((n) & 0xf) << 8)
#define LUT				0x2000

#define DPU95_RGB_TO_RGB_LUT_BITS	10
#define DPU95_RGB_TO_RGB_ADDR_MASK(n)	((n) % 2 ? 0xffc00 : 0x3ff)
#define DPU95_RGB_TO_RGB_ADDR_SHIFT(n)	((n) % 2 ? 10 : 0)
#define DPU95_RGB_TO_RGB_ADDR_R_OFFSET	0x0
#define DPU95_RGB_TO_RGB_ADDR_G_OFFSET	0x400
#define DPU95_RGB_TO_RGB_ADDR_B_OFFSET	0x800

struct dpu95_lut3d {
	void __iomem *base;
	unsigned int id;
	unsigned int index;
	struct dpu95_soc *dpu;

	unsigned int reg_offset;
};

static inline u32 dpu95_l3_read(struct dpu95_lut3d *l3, unsigned int offset)
{
	if (l3->dpu->trusty_dev)
		return trusty_fast_call32(l3->dpu->trusty_dev,
					  SMC_IMX_DPU_REG_GET,
					  l3->reg_offset, offset, 0);
	else
		return readl(l3->base + offset);
}

static inline void dpu95_l3_write(struct dpu95_lut3d *l3,
				  unsigned int offset, u32 value)
{
	if (l3->dpu->trusty_dev)
		trusty_fast_call32(l3->dpu->trusty_dev,
				   SMC_IMX_DPU_REG_SET,
				   l3->reg_offset, offset, value);
	else
		writel(value, l3->base + offset);
}

static inline void dpu95_l3_write_mask(struct dpu95_lut3d *l3,
				       unsigned int offset, u32 mask, u32 value)
{
	u32 tmp;

	tmp = dpu95_l3_read(l3, offset);
	tmp &= ~mask;
	dpu95_l3_write(l3, offset, tmp | value);
}

static void dpu95_l3_enable_shden(struct dpu95_lut3d *l3)
{
	dpu95_l3_write_mask(l3, STATICCONTROL, SHDEN, SHDEN);
}

static void dpu95_l3_control_init(struct dpu95_lut3d *l3)
{
	dpu95_l3_write(l3, CONTROL, IDX_BITS(0xa));
}

void dpu95_l3_mode(struct dpu95_lut3d *l3, enum dpu95_l3_mode m)
{
	struct dpu95_soc *dpu = l3->dpu;
	const struct dpu95_data *data = dpu->data;

	dpu95_l3_write_mask(l3, CONTROL, MODE_MASK, m);

	/*
	 * According to spec, for 3D LUT mode the calculated 12-bit RGB
	 * output values can be spatially dithered to 10-bit resolution.
	 * Always enable ditering for 3D LUT mode, assuming that after
	 * the LUT3D unit, no dedicated dither unit is implemented or the
	 * dither unit doesn't accept 12bit input.
	 */
	if (data->lut3d_dith_en_disable_10bit) {
		if (m == L3_MODE_LUT3D)
			/* dither to output 10bit */
			dpu95_l3_write_mask(l3, CONTROL, DITH_EN, DITH_EN);
		else
			/* output is 10bit */
			dpu95_l3_write_mask(l3, CONTROL, DITH_EN, 0);
	} else {
		/* always enable DITH_EN to output 10bit */
		dpu95_l3_write_mask(l3, CONTROL, DITH_EN, DITH_EN);
	}
}

static inline u32 dpu95_l3_rgb_to_rgb_addr_offset(int n)
{
	return (n % 4 > 1 ? 0x1000 : 0) + ((n / 4) * 4);
}

void dpu95_l3_set_rgb_to_rgb_lut(struct dpu95_lut3d *l3,
				 struct drm_property_blob *lut_blob)
{
	struct drm_color_lut *lut;
	int i;

	if (!lut_blob)
		return;

	lut = lut_blob->data;

	for (i = 0; i < DPU95_RGB_TO_RGB_LUT_SIZE; i++) {
		struct drm_color_lut hwlut = {
			.red = drm_color_lut_extract(lut[i].red, DPU95_RGB_TO_RGB_LUT_BITS),
			.green = drm_color_lut_extract(lut[i].green, DPU95_RGB_TO_RGB_LUT_BITS),
			.blue = drm_color_lut_extract(lut[i].blue, DPU95_RGB_TO_RGB_LUT_BITS)
		};
		unsigned int reg;
		u32 mask, val;

		/* red */
		reg = LUT + DPU95_RGB_TO_RGB_ADDR_R_OFFSET + dpu95_l3_rgb_to_rgb_addr_offset(i);
		mask = DPU95_RGB_TO_RGB_ADDR_MASK(i);
		val = hwlut.red << DPU95_RGB_TO_RGB_ADDR_SHIFT(i);
		dpu95_l3_write_mask(l3, reg, mask, val);

		/* green */
		reg = LUT + DPU95_RGB_TO_RGB_ADDR_G_OFFSET + dpu95_l3_rgb_to_rgb_addr_offset(i);
		mask = DPU95_RGB_TO_RGB_ADDR_MASK(i);
		val = hwlut.green << DPU95_RGB_TO_RGB_ADDR_SHIFT(i);
		dpu95_l3_write_mask(l3, reg, mask, val);

		/* blue */
		reg = LUT + DPU95_RGB_TO_RGB_ADDR_B_OFFSET + dpu95_l3_rgb_to_rgb_addr_offset(i);
		mask = DPU95_RGB_TO_RGB_ADDR_MASK(i);
		val = hwlut.blue << DPU95_RGB_TO_RGB_ADDR_SHIFT(i);
		dpu95_l3_write_mask(l3, reg, mask, val);
	}
}

struct dpu95_lut3d *dpu95_l3_get(struct dpu95_soc *dpu, unsigned int id)
{
	struct dpu95_lut3d *l3;
	int i;

	for (i = 0; i < ARRAY_SIZE(dpu->l3); i++) {
		l3 = dpu->l3[i];
		if (l3->id == id)
			break;
	}

	if (i == ARRAY_SIZE(dpu->l3))
		return ERR_PTR(-EINVAL);

	return l3;
}

void dpu95_l3_hw_init(struct dpu95_soc *dpu, unsigned int index)
{
	struct dpu95_lut3d *l3 = dpu->l3[index];

	dpu95_l3_enable_shden(l3);
	dpu95_l3_control_init(l3);
}

int dpu95_l3_init(struct dpu95_soc *dpu, unsigned int index,
		  unsigned int id, enum dpu95_unit_type type,
		  unsigned long aux_base, unsigned long base,
		  unsigned long dpu_base)
{
	struct dpu95_lut3d *l3;

	l3 = devm_kzalloc(dpu->dev, sizeof(*l3), GFP_KERNEL);
	if (!l3)
		return -ENOMEM;

	dpu->l3[index] = l3;
	l3->reg_offset = base - dpu_base;

	l3->base = devm_ioremap(dpu->dev, base, SZ_16K);
	if (!l3->base)
		return -ENOMEM;

	l3->dpu = dpu;
	l3->id = id;
	l3->index = index;

	return 0;
}
