// SPDX-License-Identifier: GPL-2.0+
/*
 * Board support & interactive toolkit for Xiaomi Redmi Note 8 Pro (begonia / MT6785).
 */

#include <ansi.h>
#include <command.h>
#include <console.h>
#include <dm.h>
#include <dm/root.h>
#include <dm/uclass-internal.h>
#include <env.h>
#include <fdt_support.h>
#include <init.h>
#include <lmb.h>
#include <log.h>
#include <power/pmic.h>
#include <sysreset.h>
#include <time.h>
#include <watchdog.h>
#include <asm/io.h>
#include <asm/system.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include "begonia.h"

DECLARE_GLOBAL_DATA_PTR;

#define MT6785_KPD_MEM1			0x10010004UL

/* MT6359 PMIC registers (verified from MT6785 upmu_hw.h) */
#define MT6359_HWCID			0x0008U
#define MT6359_TOPSTATUS		0x002aU
#define MT6359_RTC_BBPU			0x0588U
#define MT6359_RTC_PDN1			0x05b4U
#define MT6359_RTC_SPAR0		0x05b8U
#define MT6359_RTC_PROT			0x05bcU
#define MT6359_RTC_WRTGR		0x05c2U

#define MT6359_RTC_BBPU_CBUSY		BIT(6)
#define MT6359_RTC_PROT_UNLOCK1		0x586aU
#define MT6359_RTC_PROT_UNLOCK2		0x9136U
#define MT6359_RTC_PDN1_REC_MASK	0x0030U
#define MT6359_RTC_PDN1_FAC_RESET	BIT(4)
#define MT6359_RTC_PDN1_FAST_BOOT	BIT(13)

int board_init(void)
{
	/* Power up MT6360 LDO3/LDO5 & ungate MSDC1 clocks before initr_mmc() */
	begonia_sd_hw_init();
	return 0;
}

int misc_init_r(void)
{
	phys_addr_t addr;

	env_set_hex("fb_addr", (ulong)mt6785_fb_base);
	env_set_ulong("fb_stride", mt6785_fb_stride);
	env_set_ulong("fb_src", mt6785_fb_source);
	env_set_ulong("cntfrq_hz", (ulong)mt6785_raw_cntfrq);
	env_set_ulong("boot_el", current_el());
	if (mt6785_lk_fdt_addr)
		env_set_hex("fdt_lk_addr", (ulong)mt6785_lk_fdt_addr);

	if (!env_get("kernel_addr_r")) {
		if (!lmb_alloc_mem(LMB_MEM_ALLOC_MAX, SZ_2M, &addr, SZ_64M, LMB_NONE))
			env_set_hex("kernel_addr_r", addr);
	}

	return 0;
}

int board_late_init(void)
{
	return 0;
}

struct udevice *begonia_get_pmic(void)
{
	struct udevice *pmic = NULL;

	if (uclass_first_device_err(UCLASS_PMIC, &pmic))
		return NULL;
	return pmic;
}

void begonia_read_keys(struct udevice *pmic, bool *vol_up,
		       bool *vol_dn, bool *pwr, u32 *raw_kpd, int *raw_top)
{
	u32 kpd = readl((void __iomem *)MT6785_KPD_MEM1) & 0xffffU;
	int top = pmic ? pmic_reg_read(pmic, MT6359_TOPSTATUS) : -1;

	if (raw_kpd)
		*raw_kpd = kpd;
	if (raw_top)
		*raw_top = top;

	*vol_up = !(kpd & BIT(0));
	*vol_dn = !(kpd & BIT(1));
	*pwr = (top >= 0) ? !(top & 0x2) : false;
}

void begonia_wait_any_key(const char *prompt)
{
	struct udevice *pmic = begonia_get_pmic();
	bool vu, vd, pw;

	if (prompt)
		printf("\n  %s", prompt);

	for (;;) {
		begonia_read_keys(pmic, &vu, &vd, &pw, NULL, NULL);
		if (!vu && !vd && !pw)
			break;
		schedule();
		mdelay(20);
	}
	while (tstc())
		getchar();

	for (;;) {
		begonia_read_keys(pmic, &vu, &vd, &pw, NULL, NULL);
		if (vu || vd || pw)
			break;
		schedule();
		mdelay(20);
	}

	for (;;) {
		begonia_read_keys(pmic, &vu, &vd, &pw, NULL, NULL);
		if (!vu && !vd && !pw)
			break;
		schedule();
		mdelay(20);
	}
	mdelay(40);
	while (tstc())
		getchar();
}

static int mt6359_rtc_wait_busy(struct udevice *pmic)
{
	ulong start = get_timer(0);

	while (get_timer(start) < 200) {
		int bbpu = pmic_reg_read(pmic, MT6359_RTC_BBPU);

		if (bbpu >= 0 && !(bbpu & MT6359_RTC_BBPU_CBUSY))
			return 0;
		mdelay(1);
	}
	return -ETIMEDOUT;
}

static int mt6359_rtc_write_trigger(struct udevice *pmic)
{
	int ret = pmic_reg_write(pmic, MT6359_RTC_WRTGR, 1);

	if (ret)
		return ret;
	return mt6359_rtc_wait_busy(pmic);
}

static int mt6359_rtc_set_boot_flag(const char *mode)
{
	struct udevice *pmic = begonia_get_pmic();
	int pdn1;
	u32 val;

	if (!pmic)
		return -ENODEV;

	pmic_reg_write(pmic, MT6359_RTC_PROT, MT6359_RTC_PROT_UNLOCK1);
	mt6359_rtc_write_trigger(pmic);
	pmic_reg_write(pmic, MT6359_RTC_PROT, MT6359_RTC_PROT_UNLOCK2);
	mt6359_rtc_write_trigger(pmic);

	pdn1 = pmic_reg_read(pmic, MT6359_RTC_PDN1);
	if (pdn1 < 0)
		return pdn1;

	val = (u32)pdn1 & 0xffffU;
	val &= ~(MT6359_RTC_PDN1_REC_MASK | MT6359_RTC_PDN1_FAST_BOOT);

	if (!strcmp(mode, "fastboot"))
		val |= MT6359_RTC_PDN1_FAST_BOOT;
	else if (!strcmp(mode, "recovery"))
		val |= MT6359_RTC_PDN1_FAC_RESET;

	pmic_reg_write(pmic, MT6359_RTC_PDN1, val);
	mt6359_rtc_write_trigger(pmic);

	return pmic_reg_read(pmic, MT6359_RTC_PDN1);
}

static bool begonia_get_cmdline_val(const char *key, char *out, size_t out_sz)
{
	const void *fdt = (const void *)(uintptr_t)mt6785_lk_fdt_addr;
	int chosen, len = 0;
	const char *args, *p;
	size_t klen = strlen(key);

	if (!fdt || fdt_check_header(fdt))
		return false;

	chosen = fdt_path_offset(fdt, "/chosen");
	if (chosen < 0)
		return false;

	args = fdt_getprop(fdt, chosen, "bootargs", &len);
	if (!args || len <= 0)
		return false;

	p = args;
	while ((p = strstr(p, key)) != NULL) {
		if ((p == args || p[-1] == ' ') && p[klen] == '=') {
			const char *val = p + klen + 1;
			size_t i = 0;

			while (val[i] && val[i] != ' ' && i + 1 < out_sz) {
				out[i] = val[i];
				i++;
			}
			out[i] = '\0';
			return true;
		}
		p += klen;
	}
	return false;
}

void begonia_screen_header(const char *title)
{
	puts(ANSI_CLEAR_CONSOLE);
	printf(ANSI_CURSOR_POSITION, 4, 1);
	printf("  %s%s%s\n", ANSI_COLOR_REVERSE, title, ANSI_COLOR_RESET);
	puts("  -----------------------------------------\n");
}

int begonia_do_reboot(const char *mode)
{
	int res;

	begonia_screen_header(" REBOOTING DEVICE ");
	printf("\n  Target : %s\n", mode);

	res = mt6359_rtc_set_boot_flag(mode);
	if (res >= 0)
		printf("  MT6359 : RTC_PDN1 = 0x%04x (OK)\n", res & 0xffff);
	else
		printf("  MT6359 : RTC write err (%d)\n", res);

	printf("\n  Restarting now via PSCI...\n");
	mdelay(300);
	sysreset_walk_halt(SYSRESET_COLD);
	return 0;
}

static int cmd_begonia_poweroff(void)
{
	begonia_screen_header(" POWERING OFF DEVICE ");
	printf("\n  Sending PSCI SYSTEM_OFF...\n");
	mdelay(300);
	sysreset_walk_halt(SYSRESET_POWER_OFF);
	return 0;
}

static int cmd_begonia_info(void)
{
	struct udevice *pmic = begonia_get_pmic();
	u64 total_mb = 0;
	char serial[32] = "unknown";
	char hwc[16] = "?", hwver[16] = "?";
	char vbs[16] = "?", breason[24] = "?";

	for (unsigned int i = 0; i < mt6785_n_banks; i++)
		total_mb += mt6785_banks[i].size >> 20;

	begonia_get_cmdline_val("androidboot.serialno", serial, sizeof(serial));
	begonia_get_cmdline_val("androidboot.hwc", hwc, sizeof(hwc));
	begonia_get_cmdline_val("androidboot.hwversion", hwver, sizeof(hwver));
	begonia_get_cmdline_val("androidboot.verifiedbootstate", vbs, sizeof(vbs));
	begonia_get_cmdline_val("androidboot.bootreason", breason, sizeof(breason));

	begonia_screen_header(" SYSTEM & HARDWARE INFO ");
	printf("\n");
	printf("  Device : Redmi Note 8 Pro (begonia)\n");
	printf("  SoC    : MT6785 Helio G90T (ARM64)\n");
	printf("  Exec   : EL%d  Uptime: %lu ms\n",
	       current_el(), get_timer(0));
	printf("  Timer  : %llu Hz (13 MHz ref)\n", mt6785_raw_cntfrq);
	printf("\n");
	printf("  [ Memory & Display ]\n");
	printf("  DRAM   : %llu MB (%u bank%s)\n",
	       total_mb, mt6785_n_banks, mt6785_n_banks == 1 ? "" : "s");
	printf("  Reloc  : 0x%08lx  Rmem: %u\n",
	       gd->relocaddr, mt6785_n_rmem);
	printf("  FB     : 0x%08llx (1080x2340@32)\n", mt6785_fb_base);
	printf("\n");
	printf("  [ External SDCard & MT6360 ]\n");
	printf("  MT6360 : ID=0x%02x  LDO3/5=%s\n",
	       begonia_mt6360_id >= 0 ? (begonia_mt6360_id & 0xff) : 0,
	       begonia_mt6360_ldo_ok ? "3.0V OK" : "ERR");
	printf("  SDCard : %s", begonia_sd_ready ? "READY" : "NONE");
	if (begonia_sd_ready)
		printf(" (%llu MB)", begonia_sd_size_mb);
	printf("  EFI=%d\n", begonia_efi_count);
	printf("\n");
	printf("  [ MT6359 PMIC Live Registers ]\n");
	if (pmic) {
		int hwcid = pmic_reg_read(pmic, MT6359_HWCID);
		int top = pmic_reg_read(pmic, MT6359_TOPSTATUS);
		int pdn1 = pmic_reg_read(pmic, MT6359_RTC_PDN1);
		int bbpu = pmic_reg_read(pmic, MT6359_RTC_BBPU);

		printf("  HWCID  : 0x%04x  TOP : 0x%04x\n",
		       hwcid & 0xffff, top & 0xffff);
		printf("  PDN1   : 0x%04x  BBPU: 0x%04x\n",
		       pdn1 & 0xffff, bbpu & 0xffff);
	} else {
		printf("  PMIC   : NOT PROBED\n");
	}
	printf("\n");
	printf("  [ LK Boot Handoff ]\n");
	printf("  Serial : %s\n", serial);
	printf("  HW/Ver : %s / %s  State: %s\n", hwc, hwver, vbs);
	printf("  Reason : %s\n", breason);

	begonia_wait_any_key("Press any button to return...");
	return 0;
}

static int cmd_begonia_keytest(void)
{
	struct udevice *pmic = begonia_get_pmic();
	bool vu, vd, pw;
	bool prev_vu = false, prev_vd = false, prev_pw = false;
	u32 cnt_vu = 0, cnt_vd = 0, cnt_pw = 0;
	u32 raw_kpd = 0;
	int raw_top = 0;
	int combo_ticks = 0;

	begonia_screen_header(" LIVE HARDWARE BUTTON TEST ");

	for (;;) {
		begonia_read_keys(pmic, &vu, &vd, &pw, &raw_kpd, &raw_top);
		if (!vu && !vd && !pw)
			break;
		schedule();
		mdelay(20);
	}

	printf(ANSI_CURSOR_POSITION, 8, 1);
	printf("  Press Vol+, Vol-, or Power to test!\n\n");
	printf("  -----------------------------------------\n");
	printf(ANSI_CURSOR_POSITION, 22, 1);
	printf("  Hold Vol+ and Vol- together to exit.");

	for (;;) {
		begonia_read_keys(pmic, &vu, &vd, &pw, &raw_kpd, &raw_top);

		if (vu && !prev_vu)
			cnt_vu++;
		if (vd && !prev_vd)
			cnt_vd++;
		if (pw && !prev_pw)
			cnt_pw++;
		prev_vu = vu;
		prev_vd = vd;
		prev_pw = pw;

		printf(ANSI_CURSOR_POSITION, 12, 1);
		printf("  Volume Up   : %s%-11s%s  (x%u)   \n",
		       vu ? ANSI_COLOR_REVERSE : "",
		       vu ? " [PRESSED] " : " released  ",
		       vu ? ANSI_COLOR_RESET : "", cnt_vu);
		printf("  Volume Down : %s%-11s%s  (x%u)   \n",
		       vd ? ANSI_COLOR_REVERSE : "",
		       vd ? " [PRESSED] " : " released  ",
		       vd ? ANSI_COLOR_RESET : "", cnt_vd);
		printf("  Power Key   : %s%-11s%s  (x%u)   \n\n",
		       pw ? ANSI_COLOR_REVERSE : "",
		       pw ? " [PRESSED] " : " released  ",
		       pw ? ANSI_COLOR_RESET : "", cnt_pw);
		printf("  KPD_MEM1 : 0x%04x   PMIC_TOP : 0x%04x   \n",
		       raw_kpd & 0xffff, raw_top & 0xffff);

		if (vu && vd) {
			combo_ticks++;
			if (combo_ticks >= 12)
				break;
		} else {
			combo_ticks = 0;
		}

		schedule();
		mdelay(20);
	}

	for (;;) {
		begonia_read_keys(pmic, &vu, &vd, &pw, NULL, NULL);
		if (!vu && !vd && !pw)
			break;
		schedule();
		mdelay(20);
	}
	mdelay(40);
	while (tstc())
		getchar();

	return 0;
}

static int cmd_begonia_memmap(void)
{
	unsigned int shown = 0;
	const unsigned int per_page = 24;

	begonia_screen_header(" MEMORY & RESERVED MAP ");
	printf("\n  [ DRAM Banks ]\n");
	for (unsigned int i = 0; i < mt6785_n_banks; i++) {
		u64 start = mt6785_banks[i].addr;
		u64 size = mt6785_banks[i].size;

		printf("  #%u: 0x%09llx +%llu MB\n", i, start, size >> 20);
	}
	printf("  U-Boot Reloc : 0x%08lx\n", gd->relocaddr);
	printf("  Page Tables  : 0x%08lx (256 KB)\n", gd->arch.tlb_addr);
	printf("\n  [ LK Reserved Regions (%u total) ]\n", mt6785_n_rmem);

	for (unsigned int i = 0; i < mt6785_n_rmem; i++) {
		u64 kb = mt6785_rmem[i].size >> 10;

		if (kb >= 1024)
			printf("  0x%08llx %4lluM %.18s\n",
			       mt6785_rmem[i].addr, kb >> 10, mt6785_rmem[i].name);
		else
			printf("  0x%08llx %4lluK %.18s\n",
			       mt6785_rmem[i].addr, kb, mt6785_rmem[i].name);

		shown++;
		if (shown >= per_page && i + 1 < mt6785_n_rmem) {
			begonia_wait_any_key("Press any button for next page...");
			begonia_screen_header(" RESERVED MAP (CONT.) ");
			printf("\n");
			shown = 0;
		}
	}

	begonia_wait_any_key("Press any button to return...");
	return 0;
}

static int cmd_begonia_lkinfo(void)
{
	const void *fdt = (const void *)(uintptr_t)mt6785_lk_fdt_addr;
	int chosen, len = 0;
	const char *args;

	begonia_screen_header(" LK DEVICE TREE & BOOTARGS ");

	if (!fdt || fdt_check_header(fdt)) {
		printf("\n  No valid LK FDT found.\n");
		begonia_wait_any_key("Press any button to return...");
		return 0;
	}

	printf("\n  LK FDT : 0x%08llx (%u bytes)\n",
	       mt6785_lk_fdt_addr, fdt_totalsize(fdt));

	chosen = fdt_path_offset(fdt, "/chosen");
	args = (chosen >= 0) ? fdt_getprop(fdt, chosen, "bootargs", &len) : NULL;
	if (!args || len <= 0) {
		printf("  No /chosen/bootargs found.\n");
		begonia_wait_any_key("Press any button to return...");
		return 0;
	}

	printf("  Cmdline (%d bytes):\n\n", len);

	unsigned int line_cnt = 0;
	const char *p = args;

	while (*p) {
		char tok[40];
		size_t n = 0;

		while (*p == ' ')
			p++;
		if (!*p)
			break;
		while (*p && *p != ' ' && n + 1 < sizeof(tok))
			tok[n++] = *p++;
		while (*p && *p != ' ')
			p++;
		tok[n] = '\0';

		printf("  %s\n", tok);
		line_cnt++;
		if (line_cnt >= 32 && *p) {
			begonia_wait_any_key("Press any button for next page...");
			begonia_screen_header(" LK BOOTARGS (CONT.) ");
			printf("\n");
			line_cnt = 0;
		}
	}

	begonia_wait_any_key("Press any button to return...");
	return 0;
}

static void begonia_fill_fb_solid(u32 color)
{
	volatile u32 *fb = (volatile u32 *)(uintptr_t)mt6785_fb_base;
	u32 stride_px = mt6785_fb_stride / 4;

	for (u32 y = 0; y < MT6785_FB_HEIGHT; y++) {
		volatile u32 *row = fb + (size_t)y * stride_px;

		for (u32 x = 0; x < MT6785_FB_WIDTH; x++)
			row[x] = color;
	}
	asm volatile("dsb sy" ::: "memory");
}

static void begonia_fill_fb_bars(void)
{
	static const u32 bars[8] = {
		0xffffffffU, 0xffffff00U, 0xff00ffffU, 0xff00ff00U,
		0xffff00ffU, 0xffff0000U, 0xff0000ffU, 0xff000000U,
	};
	volatile u32 *fb = (volatile u32 *)(uintptr_t)mt6785_fb_base;
	u32 stride_px = mt6785_fb_stride / 4;

	for (u32 y = 0; y < MT6785_FB_HEIGHT; y++) {
		volatile u32 *row = fb + (size_t)y * stride_px;

		for (u32 x = 0; x < MT6785_FB_WIDTH; x++) {
			u32 idx = (x * 8) / MT6785_FB_WIDTH;

			if (idx > 7)
				idx = 7;
			row[x] = bars[idx];
		}
	}
	asm volatile("dsb sy" ::: "memory");
}

static void begonia_fill_fb_gradient(void)
{
	volatile u32 *fb = (volatile u32 *)(uintptr_t)mt6785_fb_base;
	u32 stride_px = mt6785_fb_stride / 4;

	for (u32 y = 0; y < MT6785_FB_HEIGHT; y++) {
		volatile u32 *row = fb + (size_t)y * stride_px;
		u32 band = (y * 3) / MT6785_FB_HEIGHT;

		for (u32 x = 0; x < MT6785_FB_WIDTH; x++) {
			u32 v = (x * 255U) / (MT6785_FB_WIDTH - 1);
			u32 c = 0xff000000U;

			if (band == 0)
				c |= (v << 16);
			else if (band == 1)
				c |= (v << 8);
			else
				c |= v;
			row[x] = c;
		}
	}
	asm volatile("dsb sy" ::: "memory");
}

static int cmd_begonia_lcdtest(void)
{
	static const u32 solids[4] = {
		0xffff0000U, 0xff00ff00U, 0xff0000ffU, 0xffffffffU,
	};

	begonia_screen_header(" DISPLAY COLOR & PIXEL TEST ");
	printf("\n  6 full-screen patterns:\n");
	printf("  1. Red   2. Green   3. Blue\n");
	printf("  4. White 5. Bars    6. Gradient\n");
	begonia_wait_any_key("Press any button to start...");

	for (int i = 0; i < 4; i++) {
		begonia_fill_fb_solid(solids[i]);
		begonia_wait_any_key(NULL);
	}

	begonia_fill_fb_bars();
	begonia_wait_any_key(NULL);

	begonia_fill_fb_gradient();
	begonia_wait_any_key(NULL);

	puts(ANSI_CLEAR_CONSOLE);
	return 0;
}

static void begonia_dm_walk(struct udevice *dev, unsigned int *shown)
{
	struct udevice *child;
	u32 flags = dev_get_flags(dev);

	printf("  [%c] %-10.10s %-14.14s %.11s\n",
	       (flags & DM_FLAG_ACTIVATED) ? '+' : ' ',
	       dev->uclass ? dev->uclass->uc_drv->name : "?",
	       dev->driver ? dev->driver->name : "?",
	       dev->name);
	(*shown)++;

	if (*shown >= 34) {
		begonia_wait_any_key("Press any button for next page...");
		begonia_screen_header(" ACTIVE DRIVERS (CONT.) ");
		printf("\n  [P] Class      Driver         Name\n");
		printf("  -----------------------------------------\n");
		*shown = 0;
	}

	device_foreach_child(child, dev)
		begonia_dm_walk(child, shown);
}

static int cmd_begonia_dm(void)
{
	unsigned int shown = 0;
	struct udevice *root = dm_root();

	begonia_screen_header(" ACTIVE U-BOOT DRIVERS ");
	printf("\n  [P] Class      Driver         Name\n");
	printf("  -----------------------------------------\n");
	if (root)
		begonia_dm_walk(root, &shown);
	begonia_wait_any_key("Press any button to return...");
	return 0;
}

static int cmd_begonia_menu(void)
{
	for (;;) {
		begonia_rebuild_bootmenu();
		run_command("bootmenu", 0);
	}
	return 0;
}

static int do_begonia(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	if (argc < 2)
		return CMD_RET_USAGE;

	if (!strcmp(argv[1], "menu"))
		return cmd_begonia_menu();
	if (!strcmp(argv[1], "shell"))
		return cmd_begonia_shell();
	if (!strcmp(argv[1], "efiscan"))
		return cmd_begonia_efiscan();
	if (!strcmp(argv[1], "bootefi") && argc >= 4)
		return cmd_begonia_bootefi((int)simple_strtol(argv[2], NULL, 10), argv[3]);
	if (!strcmp(argv[1], "bootlinux") && argc >= 3)
		return cmd_begonia_bootlinux((int)simple_strtol(argv[2], NULL, 10));
	if (!strcmp(argv[1], "usbhost"))
		return cmd_begonia_usbhost();
	if (!strcmp(argv[1], "bootmgr"))
		return cmd_begonia_bootmgr();
	if (!strcmp(argv[1], "info"))
		return cmd_begonia_info();
	if (!strcmp(argv[1], "keytest"))
		return cmd_begonia_keytest();
	if (!strcmp(argv[1], "memmap"))
		return cmd_begonia_memmap();
	if (!strcmp(argv[1], "lkinfo"))
		return cmd_begonia_lkinfo();
	if (!strcmp(argv[1], "lcdtest"))
		return cmd_begonia_lcdtest();
	if (!strcmp(argv[1], "dm"))
		return cmd_begonia_dm();
	if (!strcmp(argv[1], "poweroff"))
		return cmd_begonia_poweroff();
	if (!strcmp(argv[1], "reboot") && argc >= 3)
		return begonia_do_reboot(argv[2]);

	return CMD_RET_USAGE;
}

U_BOOT_CMD(
	begonia, 4, 0, do_begonia,
	"Xiaomi Redmi Note 8 Pro (MT6785) board toolkit",
	"menu | shell | efiscan | bootefi <part> <path> | info | keytest | memmap | lkinfo | lcdtest | dm | poweroff | reboot <normal|fastboot|recovery>"
);
