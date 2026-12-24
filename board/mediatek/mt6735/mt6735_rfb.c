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

static int fdt_pack_fb_reg(u32 *reg, int ac, int sc)
{
	if (ac == 1 && sc == 1) {
		reg[0] = cpu_to_fdt32(SIMPLEFB_BASE);
		reg[1] = cpu_to_fdt32(SIMPLEFB_SIZE);
		return 2;
	}

	if (ac == 2 && sc == 2) {
		reg[0] = cpu_to_fdt32(SIMPLEFB_BASE >> 32);
		reg[1] = cpu_to_fdt32(SIMPLEFB_BASE);
		reg[2] = cpu_to_fdt32(SIMPLEFB_SIZE >> 32);
		reg[3] = cpu_to_fdt32(SIMPLEFB_SIZE);
		return 4;
	}

	return -FDT_ERR_BADSTRUCTURE;
}

/*
 * Preserve the framebuffer initialized by LK at 0x7f000000..0x80000000.
 * The kernel DTB may already describe it under /chosen (simple-framebuffer);
 * never overwrite that node. Make sure the memory is reserved no-map so Linux
 * does not hand it to the page allocator.
 */
static int fdt_preserve_simplefb(void *blob)
{
	fdt32_t expected[4];
	int ac, sc, nreg, rsv, node, len, ret;

	ac = fdt_address_cells(blob, 0);
	sc = fdt_size_cells(blob, 0);
	nreg = fdt_pack_fb_reg((u32 *)expected, ac, sc);
	if (nreg < 0)
		return nreg;

	rsv = fdt_path_offset(blob, "/reserved-memory");
	if (rsv < 0) {
		rsv = fdt_find_or_add_subnode(blob, 0, "reserved-memory");
		if (rsv < 0)
			return rsv;

		ret = fdt_setprop_u32(blob, rsv, "#address-cells", ac);
		if (ret)
			return ret;
		ret = fdt_setprop_u32(blob, rsv, "#size-cells", sc);
		if (ret)
			return ret;
		ret = fdt_setprop(blob, rsv, "ranges", NULL, 0);
		if (ret)
			return ret;
	}

	if (!fdt_getprop(blob, rsv, "#address-cells", NULL))
		fdt_setprop_u32(blob, rsv, "#address-cells", ac);
	if (!fdt_getprop(blob, rsv, "#size-cells", NULL))
		fdt_setprop_u32(blob, rsv, "#size-cells", sc);
	if (!fdt_getprop(blob, rsv, "ranges", NULL))
		fdt_setprop(blob, rsv, "ranges", NULL, 0);

	fdt_for_each_subnode(node, blob, rsv) {
		const void *reg = fdt_getprop(blob, node, "reg", &len);

		if (reg && len == nreg * sizeof(fdt32_t) &&
		    !memcmp(reg, expected, len))
			return fdt_setprop(blob, node, "no-map", NULL, 0);
	}

	node = fdt_add_subnode(blob, rsv, "memory@7f000000");
	if (node == -FDT_ERR_EXISTS)
		node = fdt_path_offset(blob, "/reserved-memory/memory@7f000000");
	if (node < 0)
		return node;

	ret = fdt_setprop(blob, node, "reg", expected, nreg * sizeof(fdt32_t));
	if (ret)
		return ret;

	return fdt_setprop(blob, node, "no-map", NULL, 0);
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
