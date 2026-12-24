// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2018 MediaTek Inc.
 */
#include <dm.h>
#include <common.h>
#include <fdt_support.h>
#include <mmc.h>
#include <init.h>
#include <wdt.h>
#include <asm/io.h>
#include <asm/global_data.h>
#include <linux/delay.h>
#include <linux/libfdt.h>
#include <configs/mt6735.h>
#include <pwrap/pwrap.h>
#include "mt6735_pwrap_hal.h"

DECLARE_GLOBAL_DATA_PTR;

#ifdef CONFIG_OF_BOARD_SETUP
#define SIMPLEFB_BASE	0x7f000000ULL
#define SIMPLEFB_SIZE	0x1000000ULL
#define SIMPLEFB_END	(SIMPLEFB_BASE + SIMPLEFB_SIZE)

static int fdt_pack_fb_reg(fdt32_t *reg, int ac, int sc, u64 base, u64 size)
{
	if (ac == 1) {
		if (base > 0xffffffffULL)
			return -FDT_ERR_BADSTRUCTURE;
		reg[0] = cpu_to_fdt32((u32)base);
	} else if (ac == 2) {
		reg[0] = cpu_to_fdt32(base >> 32);
		reg[1] = cpu_to_fdt32(base);
	} else {
		return -FDT_ERR_BADSTRUCTURE;
	}

	if (sc == 1) {
		if (size > 0xffffffffULL)
			return -FDT_ERR_BADSTRUCTURE;
		reg[ac] = cpu_to_fdt32((u32)size);
	} else if (sc == 2) {
		reg[ac] = cpu_to_fdt32(size >> 32);
		reg[ac + 1] = cpu_to_fdt32(size);
	} else {
		return -FDT_ERR_BADSTRUCTURE;
	}

	return ac + sc;
}

static int fdt_parse_fb_reg(const fdt32_t *reg, int ac, int sc,
			    u64 *base, u64 *size)
{
	int idx = 0;
	u64 b, s;

	if (ac == 1) {
		b = fdt32_to_cpu(reg[idx++]);
	} else if (ac == 2) {
		b = ((u64)fdt32_to_cpu(reg[idx]) << 32) |
		    fdt32_to_cpu(reg[idx + 1]);
		idx += 2;
	} else {
		return -FDT_ERR_BADSTRUCTURE;
	}

	if (sc == 1) {
		s = fdt32_to_cpu(reg[idx++]);
	} else if (sc == 2) {
		s = ((u64)fdt32_to_cpu(reg[idx]) << 32) |
		    fdt32_to_cpu(reg[idx + 1]);
		idx += 2;
	} else {
		return -FDT_ERR_BADSTRUCTURE;
	}

	*base = b;
	*size = s;
	return idx;
}

/* Return 1 if no-map reserved-memory nodes cover the whole FB window. */
static int fdt_fb_is_covered(const void *blob, int rsv, int ac, int sc)
{
	const int cells = ac + sc;
	u64 cursor = SIMPLEFB_BASE;
	int node;

	while (cursor < SIMPLEFB_END) {
		u64 best = cursor;

		fdt_for_each_subnode(node, blob, rsv) {
			const fdt32_t *reg;
			int len, i;

			if (!fdt_getprop(blob, node, "no-map", NULL))
				continue;

			reg = fdt_getprop(blob, node, "reg", &len);
			if (!reg || len < cells * (int)sizeof(*reg))
				continue;

			for (i = 0; i + cells <= len / (int)sizeof(*reg);
			     i += cells) {
				u64 base, size, r_end;

				if (fdt_parse_fb_reg(&reg[i], ac, sc,
						     &base, &size) != cells)
					return -FDT_ERR_BADSTRUCTURE;
				if (!size)
					continue;

				r_end = base + size;
				if (r_end < base)
					r_end = ~0ULL;
				if (base <= cursor && r_end > cursor) {
					if (r_end > SIMPLEFB_END)
						r_end = SIMPLEFB_END;
					if (r_end > best)
						best = r_end;
				}
			}
		}

		if (best <= cursor)
			return 0;
		cursor = best;
	}

	return 1;
}

/* Return 1 if an existing reserved-memory node overlaps the FB window. */
static int fdt_node_overlaps_fb(const void *blob, int node, int ac, int sc)
{
	const int cells = ac + sc;
	const fdt32_t *reg;
	int len, i;

	reg = fdt_getprop(blob, node, "reg", &len);
	if (!reg || len < cells * (int)sizeof(*reg))
		return 0;

	for (i = 0; i + cells <= len / (int)sizeof(*reg); i += cells) {
		u64 base, size, r_end;

		if (fdt_parse_fb_reg(&reg[i], ac, sc, &base, &size) != cells)
			return -FDT_ERR_BADSTRUCTURE;
		if (!size)
			continue;

		r_end = base + size;
		if (r_end < base)
			r_end = ~0ULL;
		if (base < SIMPLEFB_END && r_end > SIMPLEFB_BASE)
			return 1;
	}

	return 0;
}

/* Protect existing overlapping nodes before filling uncovered gaps. */
static int fdt_fb_protect_existing(void *blob, int rsv, int ac, int sc)
{
	for (;;) {
		int node, overlap, match = -1, ret;

		fdt_for_each_subnode(node, blob, rsv) {
			if (fdt_getprop(blob, node, "no-map", NULL))
				continue;

			overlap = fdt_node_overlaps_fb(blob, node, ac, sc);
			if (overlap < 0)
				return overlap;
			if (overlap) {
				match = node;
				break;
			}
		}

		if (match < 0)
			return 0;

		ret = fdt_setprop(blob, match, "no-map", NULL, 0);
		if (ret)
			return ret;
	}
}

/* Find the first FB subrange not occupied by any reserved-memory node. */
static int fdt_fb_find_gap(const void *blob, int rsv, int ac, int sc,
			   u64 *gap_start, u64 *gap_end)
{
	const int cells = ac + sc;
	u64 cursor = SIMPLEFB_BASE;

	while (cursor < SIMPLEFB_END) {
		u64 best = cursor;
		u64 next = SIMPLEFB_END;
		int node;

		fdt_for_each_subnode(node, blob, rsv) {
			const fdt32_t *reg;
			int len, i;

			reg = fdt_getprop(blob, node, "reg", &len);
			if (!reg || len < cells * (int)sizeof(*reg))
				continue;

			for (i = 0; i + cells <= len / (int)sizeof(*reg);
			     i += cells) {
				u64 base, size, r_end;

				if (fdt_parse_fb_reg(&reg[i], ac, sc,
						     &base, &size) != cells)
					return -FDT_ERR_BADSTRUCTURE;
				if (!size)
					continue;

				r_end = base + size;
				if (r_end < base)
					r_end = ~0ULL;
				if (base <= cursor && r_end > cursor) {
					if (r_end > SIMPLEFB_END)
						r_end = SIMPLEFB_END;
					if (r_end > best)
						best = r_end;
				} else if (base > cursor && base < next) {
					next = base;
				}
			}
		}

		if (best > cursor) {
			cursor = best;
			continue;
		}

		if (next > SIMPLEFB_END)
			next = SIMPLEFB_END;
		if (next <= cursor)
			next = SIMPLEFB_END;
		*gap_start = cursor;
		*gap_end = next;
		return 1;
	}

	return 0;
}

static int fdt_fb_add_reserved(void *blob, int rsv, int ac, int sc,
			       u64 base, u64 size)
{
	fdt32_t reg[4];
	char name[48];
	int nreg, node = -FDT_ERR_EXISTS, ret, i;

	nreg = fdt_pack_fb_reg(reg, ac, sc, base, size);
	if (nreg < 0)
		return nreg;

	for (i = 0; i < 32; i++) {
		if (!i)
			snprintf(name, sizeof(name), "fb-reserved@%llx",
				 (unsigned long long)base);
		else
			snprintf(name, sizeof(name), "fb-reserved-%d@%llx", i,
				 (unsigned long long)base);

		node = fdt_add_subnode(blob, rsv, name);
		if (node != -FDT_ERR_EXISTS)
			break;
	}
	if (node < 0)
		return node;

	ret = fdt_setprop(blob, node, "reg", reg, nreg * sizeof(*reg));
	if (ret)
		return ret;

	return fdt_setprop(blob, node, "no-map", NULL, 0);
}

/*
 * Preserve the framebuffer initialized by LK at 0x7f000000..0x80000000.
 * The kernel DTB may already describe it under /chosen (simple-framebuffer);
 * never overwrite that node. Make sure the memory is reserved no-map so Linux
 * does not hand it to the page allocator. Existing no-map reserved-memory
 * nodes (including split FB/consys coverage) are left untouched when they
 * already cover the entire FB window; missing gaps are filled without
 * overlapping existing reservations.
 */
static int fdt_preserve_simplefb(void *blob)
{
	int root_ac, root_sc, ac, sc, rsv, ret, covered;

	root_ac = fdt_address_cells(blob, 0);
	root_sc = fdt_size_cells(blob, 0);
	if ((root_ac != 1 && root_ac != 2) ||
	    (root_sc != 1 && root_sc != 2))
		return -FDT_ERR_BADSTRUCTURE;

	rsv = fdt_path_offset(blob, "/reserved-memory");
	if (rsv < 0) {
		rsv = fdt_find_or_add_subnode(blob, 0, "reserved-memory");
		if (rsv < 0)
			return rsv;
	}

	if (!fdt_getprop(blob, rsv, "#address-cells", NULL)) {
		ret = fdt_setprop_u32(blob, rsv, "#address-cells", root_ac);
		if (ret)
			return ret;
	}
	if (!fdt_getprop(blob, rsv, "#size-cells", NULL)) {
		ret = fdt_setprop_u32(blob, rsv, "#size-cells", root_sc);
		if (ret)
			return ret;
	}
	if (!fdt_getprop(blob, rsv, "ranges", NULL)) {
		ret = fdt_setprop(blob, rsv, "ranges", NULL, 0);
		if (ret)
			return ret;
	}

	ac = fdt_address_cells(blob, rsv);
	sc = fdt_size_cells(blob, rsv);
	if ((ac != 1 && ac != 2) || (sc != 1 && sc != 2))
		return -FDT_ERR_BADSTRUCTURE;

	covered = fdt_fb_is_covered(blob, rsv, ac, sc);
	if (covered < 0)
		return covered;
	if (covered)
		return 0;

	ret = fdt_fb_protect_existing(blob, rsv, ac, sc);
	if (ret)
		return ret;

	covered = fdt_fb_is_covered(blob, rsv, ac, sc);
	if (covered < 0)
		return covered;
	if (covered)
		return 0;

	for (;;) {
		u64 gap_start, gap_end;
		int found;

		found = fdt_fb_find_gap(blob, rsv, ac, sc,
					&gap_start, &gap_end);
		if (found < 0)
			return found;
		if (!found) {
			covered = fdt_fb_is_covered(blob, rsv, ac, sc);
			if (covered < 0)
				return covered;
			return covered ? 0 : -FDT_ERR_BADSTRUCTURE;
		}

		ret = fdt_fb_add_reserved(blob, rsv, ac, sc, gap_start,
					  gap_end - gap_start);
		if (ret)
			return ret;
	}
}

/*
 * arch_fixup_fdt() calls fdt_fixup_memory_banks(), which creates a plain
 * /memory node because it does not match the mainline DTB's named
 * /memory@40000000 node. Keep the mainline 3 GiB memory node and remove the
 * duplicate /memory node so Linux sees exactly one memory range.
 */
static int fdt_dedupe_memory_nodes(void *blob)
{
	int root, node, memory_node = -1, plain_memory = -1;

	root = fdt_path_offset(blob, "/");
	if (root < 0)
		return root;

	fdt_for_each_subnode(node, blob, root) {
		const char *name = fdt_get_name(blob, node, NULL);
		const void *type;
		int len;

		if (!name)
			continue;

		type = fdt_getprop(blob, node, "device_type", &len);
		if (strcmp(name, "memory") &&
		    !(type && len >= (int)sizeof("memory") &&
		      !strcmp(type, "memory")) &&
		    strncmp(name, "memory@", 7))
			continue;

		if (!strcmp(name, "memory"))
			plain_memory = node;
		else if (memory_node < 0)
			memory_node = node;
	}

	if (memory_node >= 0 && plain_memory >= 0)
		return fdt_del_node(blob, plain_memory);

	return 0;
}

int ft_board_setup(void *blob, struct bd_info *bd)
{
	int ret;

	ret = fdt_dedupe_memory_nodes(blob);
	if (ret)
		return ret;

	return fdt_preserve_simplefb(blob);
}
#endif

int board_init(void)
{
	/* address of boot parameters */
	gd->bd->bi_boot_params = CONFIG_SYS_SDRAM_BASE + 0x100;
	return 0;
}

#ifdef CONFIG_MMC
int mmc_get_boot_dev(void)
{
	int g_mmc_devid = -1;
	char *uflag = (char *)0x41DFFFF0;

	if (!find_mmc_device(1))
		return 0;

	if (strncmp(uflag,"eMMC",4)==0) {
		g_mmc_devid = 0;
		debug("Boot From Emmc(id:%d)\n\n", g_mmc_devid);
	} else {
		g_mmc_devid = 1;
		debug("Boot From SD(id:%d)\n\n", g_mmc_devid);
	}
	return g_mmc_devid;
}

int mmc_get_env_dev(void)
{
	return mmc_get_boot_dev();
}
#endif

#ifdef CONFIG_USB_MUSB_GADGET
static void mt6735_usb_gadget_probe(void)
{
	struct udevice *dev;
	int ret;

	ret = uclass_get_device(UCLASS_USB_GADGET_GENERIC, 0, &dev);
	if (ret)
		pr_err("%s: Cannot find USB device\n", __func__);
}

#ifdef CONFIG_BOARD_EARLY_INIT_R
int board_early_init_r(void)
{
	/* Legacy MUSB gadget needs to be initialized before console_init_r(). */
	if (CONFIG_IS_ENABLED(USB_GADGET) &&
	    !CONFIG_IS_ENABLED(DM_USB_GADGET))
		mt6735_usb_gadget_probe();

	return 0;
}
#endif

int board_late_init(void)
{
	if (CONFIG_IS_ENABLED(USB_GADGET))
		mt6735_usb_gadget_probe();

	return 0;
}
#endif
