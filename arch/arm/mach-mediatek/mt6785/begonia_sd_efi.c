// SPDX-License-Identifier: GPL-2.0+
/*
 * External microSD (MSDC1 + MT6360 I2C5 LDO3/LDO5) & Dynamic ARM64 EFI
 * Bootmanager for Xiaomi Redmi Note 8 Pro (begonia / MediaTek MT6785).
 */

#include <ansi.h>
#include <command.h>
#include <console.h>
#include <dm.h>
#include <env.h>
#include <fdt_support.h>
#include <fs.h>
#include <malloc.h>
#include <mmc.h>
#include <part.h>
#include <stdio_dev.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/unaligned.h>
#include <linux/bitops.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include "begonia.h"

DECLARE_GLOBAL_DATA_PTR;

/* MT6785 Clock & GPIO physical bases */
#define TOPCKGEN_BASE			0x10000000UL
#define TOP_CLK_CFG_UPDATE		0x004U
#define TOP_CLK_CFG_UPDATE1		0x008U
#define TOP_CK_CFG_6_CLR		0x088U
#define TOP_CK_CFG_8_CLR		0x0a8U
#define TOP_CK_CFG_9_CLR		0x0b8U

#define INFRACFG_AO_BASE		0x10001000UL
#define INFRA1_CG_CLR			0x08cU
#define INFRA2_CG_CLR			0x0a8U
#define INFRA3_CG_CLR			0x0c4U

#define MT6785_GPIO_BASE		0x10005000UL
#define MT6785_GPIO_DIN0		0x200U
#define MT6785_GPIO_MODE0		0x300U

/* MT6785 I2C5 (MT6360 Sub-PMIC bus, V2 register layout) */
#define MT6785_I2C5_BASE		0x11016000UL
#define I2C_V2_DATA_PORT		0x00U
#define I2C_V2_SLAVE_ADDR		0x04U
#define I2C_V2_INTR_MASK		0x08U
#define I2C_V2_INTR_STAT		0x0cU
#define I2C_V2_CONTROL			0x10U
#define I2C_V2_TRANSFER_LEN		0x14U
#define I2C_V2_TRANSAC_LEN		0x18U
#define I2C_V2_DELAY_LEN		0x1cU
#define I2C_V2_TIMING			0x20U
#define I2C_V2_START			0x24U
#define I2C_V2_EXT_CONF			0x28U
#define I2C_V2_LTIMING			0x2cU
#define I2C_V2_HS			0x30U
#define I2C_V2_IO_CONFIG		0x34U
#define I2C_V2_FIFO_ADDR_CLR		0x38U
#define I2C_V2_TRANSFER_LEN_AUX		0x44U
#define I2C_V2_CLOCK_DIV		0x48U
#define I2C_V2_SOFTRESET		0x50U

#define I2C_CTRL_RS			BIT(1)
#define I2C_CTRL_CLK_EXT_EN		BIT(3)
#define I2C_CTRL_DIR_CHANGE		BIT(4)
#define I2C_CTRL_ACKERR_DET_EN		BIT(5)

#define I2C_STAT_COMP			BIT(0)
#define I2C_STAT_ACKERR			BIT(1)
#define I2C_STAT_HS_NACKERR		BIT(2)

/* MT6360 I2C addresses & LDO3 (VMC) / LDO5 (VMCH) registers */
#define MT6360_PMU_ADDR			0x34U
#define MT6360_LDO_ADDR			0x64U
#define MT6360_LDO3_EN_CTRL2		0x05U
#define MT6360_LDO3_CTRL3		0x09U
#define MT6360_LDO5_EN_CTRL2		0x0bU
#define MT6360_LDO5_CTRL0		0x0cU
#define MT6360_LDO5_CTRL3		0x0fU

int begonia_mt6360_id = -1;
int begonia_mt6360_ldo_ok = 0;
bool begonia_sd_ready = false;
u64 begonia_sd_size_mb = 0;
struct begonia_efi_entry begonia_efi_list[BEGONIA_MAX_EFI_ENTRIES];
int begonia_efi_count = 0;
int begonia_linux_part = -1;
bool begonia_linux_found = false;

static bool sd_hw_inited = false;

static void mt6785_gpio_set_mode(unsigned int gpio, u32 mode)
{
	uintptr_t reg = MT6785_GPIO_BASE + MT6785_GPIO_MODE0 + (gpio / 8U) * 0x10U;
	u32 shift = (gpio % 8U) * 4U;

	clrsetbits_le32((void __iomem *)reg, 0x7U << shift, (mode & 0x7U) << shift);
}

int begonia_sd_gpio_cd(void)
{
	/* GPIO8 = GPIO_SDHC_EINT_PIN (cd_level = 1) */
	return (readl((void __iomem *)(MT6785_GPIO_BASE + MT6785_GPIO_DIN0)) >> 8) & 1;
}

static u8 mt6360_crc8(const u8 *data, size_t len)
{
	u8 crc = 0;

	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int b = 0; b < 8; b++)
			crc = (crc & 0x80) ? ((crc << 1) ^ 0x07) : (crc << 1);
	}
	return crc;
}

static void mt6785_i2c5_reset(void)
{
	void __iomem *base = (void __iomem *)MT6785_I2C5_BASE;

	writel(0x01, base + I2C_V2_SOFTRESET);
	udelay(10);
	writel(0x00, base + I2C_V2_INTR_MASK);
	writel(0x1f, base + I2C_V2_INTR_STAT);
	writel(0x01, base + I2C_V2_FIFO_ADDR_CLR);
	writel(0x0003, base + I2C_V2_IO_CONFIG); /* Open-drain for std/fast mode */
	writel(0x04, base + I2C_V2_CLOCK_DIV);   /* div 5 (matches DTB clock-div=5) */
	writel(0x02, base + I2C_V2_DELAY_LEN);
	writel(0x00, base + I2C_V2_HS);
	/* Conservative timing (~100 kHz even at 136 MHz i2c_sel) */
	writel((2U << 8) | 0x30U, base + I2C_V2_TIMING);
	writel((2U << 6) | 0x30U, base + I2C_V2_LTIMING);
	writel(0x8001, base + I2C_V2_EXT_CONF);
}

static int mt6785_i2c5_xfer(u8 addr7, const u8 *tx, u32 txlen, u8 *rx, u32 rxlen)
{
	void __iomem *base = (void __iomem *)MT6785_I2C5_BASE;
	u32 ctrl = I2C_CTRL_ACKERR_DET_EN | I2C_CTRL_CLK_EXT_EN;
	u32 stat = 0;

	if (txlen > 8 || rxlen > 8 || (!txlen && !rxlen))
		return -EINVAL;

	writel(0x00, base + I2C_V2_INTR_MASK);
	writel(0x1f, base + I2C_V2_INTR_STAT);
	writel(0x01, base + I2C_V2_FIFO_ADDR_CLR);

	if (txlen && rxlen) {
		ctrl |= I2C_CTRL_DIR_CHANGE | I2C_CTRL_RS;
		writel((u32)addr7 << 1, base + I2C_V2_SLAVE_ADDR);
		writel(txlen, base + I2C_V2_TRANSFER_LEN);
		writel(rxlen, base + I2C_V2_TRANSFER_LEN_AUX);
		writel(2, base + I2C_V2_TRANSAC_LEN);
	} else if (txlen) {
		writel((u32)addr7 << 1, base + I2C_V2_SLAVE_ADDR);
		writel(txlen, base + I2C_V2_TRANSFER_LEN);
		writel(1, base + I2C_V2_TRANSAC_LEN);
	} else {
		writel(((u32)addr7 << 1) | 1U, base + I2C_V2_SLAVE_ADDR);
		writel(rxlen, base + I2C_V2_TRANSFER_LEN);
		writel(1, base + I2C_V2_TRANSAC_LEN);
	}

	writel(ctrl, base + I2C_V2_CONTROL);

	for (u32 i = 0; i < txlen; i++)
		writeb(tx[i], base + I2C_V2_DATA_PORT);

	writel(0x01, base + I2C_V2_START);

	for (u32 t = 0; t < 15000; t++) {
		stat = readl(base + I2C_V2_INTR_STAT);
		if (stat & (I2C_STAT_COMP | I2C_STAT_ACKERR | I2C_STAT_HS_NACKERR))
			break;
		udelay(1);
	}

	writel(stat, base + I2C_V2_INTR_STAT);

	if (!(stat & I2C_STAT_COMP) || (stat & (I2C_STAT_ACKERR | I2C_STAT_HS_NACKERR))) {
		mt6785_i2c5_reset();
		return -EIO;
	}

	for (u32 i = 0; i < rxlen; i++)
		rx[i] = readb(base + I2C_V2_DATA_PORT);

	return 0;
}

static int mt6360_ldo_read_u8(u8 reg, u8 *out)
{
	u8 cmd = reg & 0x3fU;
	u8 rx[2] = { 0 };
	u8 chk[3];
	int ret;

	ret = mt6785_i2c5_xfer(MT6360_LDO_ADDR, &cmd, 1, rx, 2);
	if (ret)
		return ret;

	chk[0] = (u8)((MT6360_LDO_ADDR << 1) | 1U);
	chk[1] = cmd;
	chk[2] = rx[0];
	if (mt6360_crc8(chk, 3) != rx[1])
		return -EBADMSG;

	*out = rx[0];
	return 0;
}

static int mt6360_ldo_write_u8(u8 reg, u8 val)
{
	u8 chk[3];
	u8 tx[4];

	chk[0] = (u8)(MT6360_LDO_ADDR << 1);
	chk[1] = reg & 0x3fU;
	chk[2] = val;

	tx[0] = chk[1];
	tx[1] = val;
	tx[2] = mt6360_crc8(chk, 3);
	tx[3] = 0x00; /* MT6360 LDO requires 1 dummy byte after CRC8 */

	return mt6785_i2c5_xfer(MT6360_LDO_ADDR, tx, 4, NULL, 0);
}

static int mt6360_ldo_update_bits(u8 reg, u8 mask, u8 val)
{
	u8 cur = 0;
	int ret = mt6360_ldo_read_u8(reg, &cur);

	if (ret)
		return ret;
	cur = (cur & ~mask) | (val & mask);
	return mt6360_ldo_write_u8(reg, cur);
}

static void begonia_mt6360_enable_sd_power(void)
{
	u8 pmu_reg = 0x00;
	u8 pmu_id = 0;

	/* Ungate I2C topckgen PDN + infracfg I2C5 gates */
	writel(BIT(7), (void __iomem *)(TOPCKGEN_BASE + TOP_CK_CFG_9_CLR));
	writel(BIT(5), (void __iomem *)(TOPCKGEN_BASE + TOP_CLK_CFG_UPDATE1));
	writel(BIT(18) | BIT(19) | BIT(20),
	       (void __iomem *)(INFRACFG_AO_BASE + INFRA2_CG_CLR));
	udelay(20);

	mt6785_i2c5_reset();

	/* Probe MT6360 PMU chip ID at 0x34 reg 0x00 (expected 0x5x) */
	if (!mt6785_i2c5_xfer(MT6360_PMU_ADDR, &pmu_reg, 1, &pmu_id, 1))
		begonia_mt6360_id = pmu_id;

	/* Enable LDO3 (VMC = 3.00V) and LDO5 (VMCH = 3.00V + SDCARD_DET) */
	int r1 = mt6360_ldo_write_u8(MT6360_LDO3_CTRL3, 0xaa);
	int r2 = mt6360_ldo_update_bits(MT6360_LDO3_EN_CTRL2, 0x40, 0x40);
	int r3 = mt6360_ldo_write_u8(MT6360_LDO5_CTRL3, 0x2a);
	int r4 = mt6360_ldo_update_bits(MT6360_LDO5_EN_CTRL2, 0x40, 0x40);
	int r5 = mt6360_ldo_update_bits(MT6360_LDO5_CTRL0, 0x40, 0x40);

	begonia_mt6360_ldo_ok = (!r1 && !r2 && !r3 && !r4 && !r5) ? 1 : 0;
	if (begonia_mt6360_ldo_ok)
		mdelay(15);
}

void begonia_usb_hw_init(void)
{
	/*
	 * Ungate MT6785 SSUSB/xHCI clocks (verified against MT6785 kernel clk table):
	 *   TOPCKGEN CFG_8_CLR (0x100000a8):
	 *     BIT(15) = usb_top_sel PDN clear  (update1 BIT(2))
	 *     BIT(23) = ssusb_top_xhci_sel PDN clear (update1 BIT(3))
	 *   INFRACFG_AO INFRA2_CG_CLR (0x100010a8):
	 *     BIT(1)  = infra_usb CG clear
	 *     BIT(31) = infra_ssusb_xhci CG clear
	 */
	writel(BIT(15) | BIT(23), (void __iomem *)(TOPCKGEN_BASE + TOP_CK_CFG_8_CLR));
	writel(BIT(2) | BIT(3), (void __iomem *)(TOPCKGEN_BASE + TOP_CLK_CFG_UPDATE1));
	writel(BIT(1) | BIT(31), (void __iomem *)(INFRACFG_AO_BASE + INFRA2_CG_CLR));
	udelay(50);
}

void begonia_sd_hw_init(void)
{
	if (sd_hw_inited)
		return;
	sd_hw_inited = true;

	/*
	 * 1. Power external microSD rails (VMC 3.0V & VMCH 3.0V) via MT6360 I2C5.
	 */
	begonia_mt6360_enable_sd_power();

	/*
	 * 2. Configure TOP_MUX_MSDC30_1 to clk26m (mux 0, clear PDN bit 7),
	 *    guaranteed always active without needing MSDCPLL init.
	 */
	writel(0x87U, (void __iomem *)(TOPCKGEN_BASE + TOP_CK_CFG_6_CLR));
	writel(BIT(24), (void __iomem *)(TOPCKGEN_BASE + TOP_CLK_CFG_UPDATE));

	/*
	 * 3. Ungate MSDC1 infracfg_ao clocks:
	 *    MSDC1_CG (infra1 bit 4), MSDC1_SCK_CG (infra1 bit 16),
	 *    MSDC1_SELF_CG (infra3 bit 1).
	 */
	writel(BIT(4) | BIT(16), (void __iomem *)(INFRACFG_AO_BASE + INFRA1_CG_CLR));
	writel(BIT(1), (void __iomem *)(INFRACFG_AO_BASE + INFRA3_CG_CLR));

	/*
	 * 4. Ensure GPIO134..139 are muxed to mode 1 (MSDC1_CLK/CMD/DAT0..3).
	 */
	for (unsigned int g = 134; g <= 139; g++)
		mt6785_gpio_set_mode(g, 1);

	/*
	 * 5. Ungate SSUSB/xHCI clocks so on-demand `usb start` never stalls.
	 */
	begonia_usb_hw_init();

	udelay(50);
}

static bool has_efi_ext(const char *name)
{
	size_t n = strlen(name);

	if (n < 5)
		return false;
	return name[n - 4] == '.' &&
	       tolower((unsigned char)name[n - 3]) == 'e' &&
	       tolower((unsigned char)name[n - 2]) == 'f' &&
	       tolower((unsigned char)name[n - 1]) == 'i';
}

static bool is_valid_arm64_pe(const u8 *buf, size_t len)
{
	u32 pe_off;
	u16 machine, opt_magic;

	if (len < 0x40 || buf[0] != 'M' || buf[1] != 'Z')
		return false;

	pe_off = get_unaligned_le32(buf + 0x3c);
	if (pe_off > len - 26)
		return false;

	if (memcmp(buf + pe_off, "PE\0\0", 4) != 0)
		return false;

	machine = get_unaligned_le16(buf + pe_off + 4);
	opt_magic = get_unaligned_le16(buf + pe_off + 24);

	/* 0xAA64 = ARM64, 0x020B = PE32+ (64-bit) */
	return machine == 0xaa64U && opt_magic == 0x020bU;
}

static bool efi_already_listed(int part, const char *path)
{
	for (int i = 0; i < begonia_efi_count; i++) {
		if (begonia_efi_list[i].part == part &&
		    !strcasecmp(begonia_efi_list[i].path, path))
			return true;
	}
	return false;
}

static void efi_make_label(const char *path, char *out, size_t out_sz)
{
	const char *p = path;
	const char *slash;

	/* Strip leading "/EFI/" if present for concise bootmenu title */
	if (strlen(p) > 5 && p[0] == '/' &&
	    tolower((unsigned char)p[1]) == 'e' &&
	    tolower((unsigned char)p[2]) == 'f' &&
	    tolower((unsigned char)p[3]) == 'i' &&
	    p[4] == '/')
		p += 5;
	else if (p[0] == '/')
		p += 1;

	/* If "BOOT/BOOTAA64.EFI", shorten to "BOOTAA64.EFI" */
	slash = strrchr(p, '/');
	if (slash && !strncasecmp(p, "BOOT/", 5))
		p = slash + 1;

	strlcpy(out, p, out_sz);
}

static void efi_try_add_candidate(const char *dev_part, int part, const char *path)
{
	static u8 hdr_buf[512] __aligned(64);
	loff_t actread = 0, fsize = 0;

	if (begonia_efi_count >= BEGONIA_MAX_EFI_ENTRIES)
		return;
	if (efi_already_listed(part, path))
		return;

	if (fs_set_blk_dev("mmc", dev_part, FS_TYPE_ANY))
		return;
	if (fs_size(path, &fsize) || fsize < 256 || fsize > (64U * 1024U * 1024U))
		return;

	if (fs_set_blk_dev("mmc", dev_part, FS_TYPE_ANY))
		return;
	if (fs_read(path, (ulong)hdr_buf, 0, sizeof(hdr_buf), &actread))
		return;

	if (!is_valid_arm64_pe(hdr_buf, (size_t)actread))
		return;

	struct begonia_efi_entry *e = &begonia_efi_list[begonia_efi_count++];

	e->part = part;
	e->size = (u32)fsize;
	strlcpy(e->path, path, sizeof(e->path));
	efi_make_label(path, e->label, sizeof(e->label));
}

static void efi_scan_dir(const char *dev_part, int part, const char *dir, int depth)
{
	struct fs_dir_stream *dirs;
	struct fs_dirent *dent;
	char subdirs[8][96];
	char files[12][96];
	int n_sub = 0, n_files = 0;

	if (begonia_efi_count >= BEGONIA_MAX_EFI_ENTRIES || depth > 3)
		return;

	if (fs_set_blk_dev("mmc", dev_part, FS_TYPE_ANY))
		return;

	dirs = fs_opendir(dir);
	if (!dirs)
		return;

	while ((dent = fs_readdir(dirs)) != NULL) {
		if (!strcmp(dent->name, ".") || !strcmp(dent->name, ".."))
			continue;

		if (dent->type == FS_DT_DIR) {
			/* At root level, only descend into EFI directory */
			if (depth == 0 && strcasecmp(dent->name, "EFI") != 0)
				continue;
			if (n_sub < 8) {
				if (!strcmp(dir, "/"))
					snprintf(subdirs[n_sub], sizeof(subdirs[0]),
						 "/%s", dent->name);
				else
					snprintf(subdirs[n_sub], sizeof(subdirs[0]),
						 "%s/%s", dir, dent->name);
				n_sub++;
			}
		} else if (dent->type == FS_DT_REG && has_efi_ext(dent->name)) {
			if (n_files < 12) {
				if (!strcmp(dir, "/"))
					snprintf(files[n_files], sizeof(files[0]),
						 "/%s", dent->name);
				else
					snprintf(files[n_files], sizeof(files[0]),
						 "%s/%s", dir, dent->name);
				n_files++;
			}
		}
	}
	fs_closedir(dirs);

	for (int i = 0; i < n_files; i++)
		efi_try_add_candidate(dev_part, part, files[i]);

	for (int i = 0; i < n_sub; i++)
		efi_scan_dir(dev_part, part, subdirs[i], depth + 1);
}

int begonia_scan_sd_efi(bool verbose)
{
	struct mmc *mmc;
	ulong saved_flags = gd->flags;

	begonia_sd_hw_init();
	begonia_efi_count = 0;
	begonia_linux_found = false;
	begonia_linux_part = -1;
	begonia_sd_ready = false;
	begonia_sd_size_mb = 0;

	if (!verbose)
		gd->flags |= GD_FLG_SILENT;

	mmc = find_mmc_device(0);
	if (mmc) {
		mmc->has_init = 0;
		if (!mmc_init(mmc)) {
			begonia_sd_ready = true;
			begonia_sd_size_mb = mmc->capacity >> 20;
		}
	}

	if (begonia_sd_ready) {
		/* Scan partitions 1..8 first, then raw superfloppy (0) */
		static const int parts[] = { 1, 2, 3, 4, 5, 6, 7, 8, 0 };

		for (size_t i = 0; i < ARRAY_SIZE(parts); i++) {
			char dev_part[16];

			snprintf(dev_part, sizeof(dev_part), "0:%d", parts[i]);
			if (!fs_set_blk_dev("mmc", dev_part, FS_TYPE_ANY)) {
				fs_close();
				/* Check for ARM64 Linux kernel (/linux/Image) */
				if (!begonia_linux_found &&
				    !fs_set_blk_dev("mmc", dev_part, FS_TYPE_ANY)) {
					if (fs_exists("/linux/Image")) {
						begonia_linux_found = true;
						begonia_linux_part = parts[i];
					}
					fs_close();
				}
				/* Priority check: /EFI/BOOT/BOOTAA64.EFI */
				if (begonia_efi_count < BEGONIA_MAX_EFI_ENTRIES) {
					efi_try_add_candidate(dev_part, parts[i],
							      "/EFI/BOOT/BOOTAA64.EFI");
					efi_scan_dir(dev_part, parts[i], "/", 0);
				}
			}
		}
	}

	if (!verbose)
		gd->flags = saved_flags;

	return begonia_efi_count;
}

void begonia_rebuild_bootmenu(void)
{
	char key[16];
	char val[160];
	int idx = 0;

	begonia_scan_sd_efi(false);

	/* Clear previous dynamic bootmenu entries */
	for (int i = 0; i < 24; i++) {
		snprintf(key, sizeof(key), "bootmenu_%d", i);
		env_set(key, NULL);
	}

	/* 1. Dynamic SDCard ARM64 Linux entry (if /linux/Image found) */
	if (begonia_linux_found && begonia_linux_part >= 0) {
		snprintf(key, sizeof(key), "bootmenu_%d", idx++);
		snprintf(val, sizeof(val), "SD Linux: Alpine ARM64 (p%d)=begonia bootlinux %d",
			 begonia_linux_part, begonia_linux_part);
		env_set(key, val);
	}

	/* 2. Dynamic ARM64 EFI entries found on external SDCard */
	for (int i = 0; i < begonia_efi_count; i++) {
		struct begonia_efi_entry *e = &begonia_efi_list[i];

		snprintf(key, sizeof(key), "bootmenu_%d", idx++);
		snprintf(val, sizeof(val), "SD EFI: %.16s (p%d)=begonia bootefi %d %s",
			 e->label, e->part, e->part, e->path);
		env_set(key, val);
	}

	/* 2. Core Begonia boot & toolkit menu entries */
	static const char *const core_entries[] = {
		"Reboot to Android (Normal)=begonia reboot normal",
		"Reboot to Fastboot Mode=begonia reboot fastboot",
		"Reboot to Recovery Mode=begonia reboot recovery",
		"Power Off Device=begonia poweroff",
		"U-Boot Shell (Virtual/USB KB)=begonia shell",
		"USB OTG Host (KB / Wireless)=begonia usbhost",
		"UEFI Boot Manager (Auto)=begonia bootmgr",
		"Rescan SDCard & EFI=begonia efiscan",
		"System & Hardware Info=begonia info",
		"Live Button & PMIC Test=begonia keytest",
		"Memory & Reserved Map=begonia memmap",
		"LK Bootargs & DTB Info=begonia lkinfo",
		"LCD Color & Pixel Test=begonia lcdtest",
		"Active Device Drivers=begonia dm",
	};

	for (size_t i = 0; i < ARRAY_SIZE(core_entries); i++) {
		snprintf(key, sizeof(key), "bootmenu_%d", idx++);
		env_set(key, core_entries[i]);
	}

	/* Dynamically center vertically based on total entry count */
	int total = idx + 1;
	int top = (53 - (total + 6)) / 2;

	if (top < 5)
		top = 5;
	env_set_ulong("bootmenu_top", (ulong)top);
	env_set_ulong("bootmenu_left", 6);
}

int cmd_begonia_efiscan(void)
{
	begonia_screen_header(" SDCARD & ARM64 EFI SCAN ");
	printf("\n  Scanning external microSD...\n\n");

	begonia_scan_sd_efi(false);

	printf("  MT6360 PMU : 0x%02x  LDO3/5: %s\n",
	       begonia_mt6360_id >= 0 ? (begonia_mt6360_id & 0xff) : 0,
	       begonia_mt6360_ldo_ok ? "3.0V OK" : "ERR");
	printf("  SD Tray CD : GPIO8 = %d\n", begonia_sd_gpio_cd());
	if (begonia_sd_ready)
		printf("  SDCard     : READY (%llu MB)\n", begonia_sd_size_mb);
	else
		printf("  SDCard     : NOT DETECTED\n");

	if (begonia_linux_found)
		printf("  Linux IMG  : /linux/Image (p%d)\n", begonia_linux_part);
	else
		printf("  Linux IMG  : none\n");

	printf("\n  [ ARM64 EFI Binaries (%d found) ]\n", begonia_efi_count);
	if (begonia_efi_count == 0) {
		printf("  None found on external SDCard.\n");
		printf("  Expected: /EFI/BOOT/BOOTAA64.EFI\n");
		printf("  (or any ARM64 .efi in /EFI/...)\n");
	} else {
		for (int i = 0; i < begonia_efi_count; i++) {
			struct begonia_efi_entry *e = &begonia_efi_list[i];

			printf("  #%d p%d %uKB %s\n",
			       i + 1, e->part, e->size >> 10, e->path);
		}
		printf("\n  Menu updated! Select it on main menu.\n");
	}

	begonia_wait_any_key("Press any button to return...");
	return 0;
}

int cmd_begonia_bootefi(int part, const char *path)
{
	char cmd[192];
	ulong load_addr, fsize;
	int ret;

	begonia_screen_header(" BOOTING ARM64 EFI (SD) ");
	printf("\n  Device : mmc 0:%d\n", part);
	printf("  File   : %s\n\n", path);

	begonia_sd_hw_init();

	load_addr = env_get_hex("kernel_addr_r", 0xc4000000UL);
	env_set("filesize", NULL);

	printf("  [1/3] Loading EFI from SDCard...\n");
	/*
	 * Use U-Boot's `load` command so EFI_LOADER records efi_set_bootdev()
	 * (enabling GRUB / systemd-boot / EFI apps to find their SD partition).
	 */
	snprintf(cmd, sizeof(cmd), "load mmc 0:%d 0x%lx \"%s\"", part, load_addr, path);
	ret = run_command(cmd, 0);
	fsize = env_get_hex("filesize", 0);
	if (ret || fsize < 256) {
		printf("  ERR: Load failed (ret=%d, %lu B)\n", ret, fsize);
		goto fallback;
	}

	printf("  [2/3] Loaded %lu bytes @ 0x%08lx\n", fsize, load_addr);
	if (!is_valid_arm64_pe((const u8 *)(uintptr_t)load_addr, (size_t)fsize)) {
		printf("  ERR: Not a valid ARM64 PE32+ EFI!\n");
		goto fallback;
	}

	printf("  [3/3] Starting bootefi...\n\n");
	snprintf(cmd, sizeof(cmd), "bootefi 0x%lx ${fdtcontroladdr}", load_addr);
	ret = run_command(cmd, 0);

	printf("\n  [!] EFI exited / failed (ret=%d)\n", ret);

fallback:
	printf("\n  EFI boot failed!\n");
	printf("  Falling back to Android in 2s...\n");
	mdelay(2000);
	return begonia_do_reboot("normal");
}

static void begonia_patch_linux_bootargs(void *fdt)
{
	int chosen = fdt_path_offset(fdt, "/chosen");
	const char *old_args = NULL;
	int old_len = 0;
	static char new_args[2048];
	size_t pos = 0;

	if (chosen < 0)
		chosen = fdt_add_subnode(fdt, 0, "chosen");
	if (chosen < 0)
		return;

	old_args = fdt_getprop(fdt, chosen, "bootargs", &old_len);
	if (old_args && old_len > 0) {
		const char *p = old_args;

		while (*p) {
			while (*p == ' ')
				p++;
			if (!*p)
				break;
			const char *start = p;

			while (*p && *p != ' ')
				p++;
			size_t tlen = (size_t)(p - start);

			/* Strip conflicting Android root/verity/quiet tokens */
			if ((tlen >= 5 && !strncmp(start, "root=", 5)) ||
			    (tlen == 5 && !strncmp(start, "quiet", 5)) ||
			    (tlen >= 14 && !strncmp(start, "skip_initramfs", 14)) ||
			    (tlen >= 22 && !strncmp(start, "androidboot.veritymode", 22)) ||
			    (tlen >= 25 && !strncmp(start, "androidboot.init_fatal_re", 25)))
				continue;

			if (pos + tlen + 2 < sizeof(new_args) - 256) {
				if (pos > 0)
					new_args[pos++] = ' ';
				memcpy(new_args + pos, start, tlen);
				pos += tlen;
			}
		}
	}

	static const char alpine_tail[] =
		" root=/dev/ram0 rw rdinit=/init init=/init rootwait"
		" androidboot.selinux=permissive androidboot.usbconfigfs=true"
		" loglevel=7 ignore_loglevel";

	if (pos + sizeof(alpine_tail) < sizeof(new_args)) {
		memcpy(new_args + pos, alpine_tail, sizeof(alpine_tail));
		fdt_setprop_string(fdt, chosen, "bootargs", new_args);
	}
}

int cmd_begonia_bootlinux(int part)
{
	/* Native MediaTek LK lower-DDR load layout (100% inside Window 1) */
	const ulong kaddr = 0x40080000UL;
	const ulong raddr = 0x46000000UL;
	const ulong faddr = 0x48000000UL;
	char cmd[160];
	ulong ksize = 0, rsize = 0;
	int ret;

	begonia_screen_header(" BOOTING ALPINE LINUX (SD) ");
	printf("\n  Device : mmc 0:%d\n", part);
	printf("  Kernel : /linux/Image\n");
	printf("  Initrd : /linux/initramfs.cpio.gz\n\n");

	begonia_sd_hw_init();

	printf("  [1/4] Loading Linux Image...\n");
	env_set("filesize", NULL);
	snprintf(cmd, sizeof(cmd), "load mmc 0:%d 0x%lx /linux/Image", part, kaddr);
	ret = run_command(cmd, 0);
	ksize = env_get_hex("filesize", 0);
	if (ret || ksize < 0x100000) {
		printf("  ERR: /linux/Image load failed (%d)\n", ret);
		goto fallback;
	}
	/* Verify ARM64 Image magic ("ARMd" at +0x38) */
	if (memcmp((const void *)(uintptr_t)(kaddr + 0x38), "ARMd", 4) != 0) {
		printf("  ERR: Invalid ARM64 Image magic!\n");
		goto fallback;
	}
	printf("  OK: %lu KB @ 0x%08lx\n", ksize >> 10, kaddr);

	printf("  [2/4] Loading initramfs...\n");
	env_set("filesize", NULL);
	snprintf(cmd, sizeof(cmd), "load mmc 0:%d 0x%lx /linux/initramfs.cpio.gz",
		 part, raddr);
	ret = run_command(cmd, 0);
	rsize = env_get_hex("filesize", 0);
	if (ret || rsize < 1024) {
		printf("  WARN: No initramfs (ret=%d)\n", ret);
		rsize = 0;
	} else {
		printf("  OK: %lu KB @ 0x%08lx\n", rsize >> 10, raddr);
	}

	printf("  [3/4] Preparing LK Device Tree...\n");
	const void *src_fdt = (const void *)(uintptr_t)mt6785_lk_fdt_addr;

	if (!src_fdt || fdt_check_header(src_fdt)) {
		/* Fallback to SDCard copy of LK DTB */
		snprintf(cmd, sizeof(cmd), "load mmc 0:%d 0x%lx /linux/begonia_lk.dtb",
			 part, faddr + 0x100000UL);
		if (run_command(cmd, 0)) {
			printf("  ERR: No valid LK DTB!\n");
			goto fallback;
		}
		src_fdt = (const void *)(uintptr_t)(faddr + 0x100000UL);
	}

	ret = fdt_open_into(src_fdt, (void *)(uintptr_t)faddr, 0x80000);
	if (ret) {
		printf("  ERR: fdt_open_into failed (%d)\n", ret);
		goto fallback;
	}
	begonia_patch_linux_bootargs((void *)(uintptr_t)faddr);

	/* Keep kernel, initrd, and FDT fixed inside lower 256 MB DDR */
	env_set("bootargs", NULL);
	env_set("fdt_high", "0xffffffffffffffff");
	env_set("initrd_high", "0xffffffffffffffff");

	printf("  [4/4] Jumping to Linux via booti...\n\n");
	if (rsize > 0)
		snprintf(cmd, sizeof(cmd), "booti %lx %lx:%lx %lx",
			 kaddr, raddr, rsize, faddr);
	else
		snprintf(cmd, sizeof(cmd), "booti %lx - %lx", kaddr, faddr);

	ret = run_command(cmd, 0);
	printf("\n  [!] booti failed (ret=%d)\n", ret);

fallback:
	printf("\n  Linux boot failed!\n");
	printf("  Falling back to Android in 2s...\n");
	mdelay(2000);
	return begonia_do_reboot("normal");
}

int cmd_begonia_usbhost(void)
{
	struct stdio_dev *ukbd;

	begonia_screen_header(" USB OTG HOST & KEYBOARD ");
	printf("\n  Initializing MT6785 xHCI + T-PHY...\n");
	printf("  Supports wired USB KB, 2.4GHz HID\n");
	printf("  wireless dongles & USB storage.\n\n");

	begonia_usb_hw_init();
	run_command("usb reset", 0);
	printf("\n");
	run_command("usb tree", 0);

	ukbd = stdio_get_by_name("usbkbd");
	if (ukbd) {
		printf("\n  USB Keyboard : ATTACHED (usbkbd)\n");
		printf("  Active in Bootmenu & U-Boot Shell!\n");
	} else {
		printf("\n  USB Keyboard : none detected\n");
		printf("  (Plug OTG hub/dongle & re-run)\n");
	}

	begonia_wait_any_key("Press any button to return...");
	return 0;
}

int cmd_begonia_bootmgr(void)
{
	int ret;

	begonia_screen_header(" UEFI BOOT MANAGER (AUTO) ");
	printf("\n  Scanning SD/USB EFI Boot Manager...\n\n");

	begonia_sd_hw_init();
	ret = run_command("bootefi bootmgr", 0);

	printf("\n  [!] UEFI BootMgr exited (ret=%d)\n", ret);
	printf("  Falling back to Android in 2s...\n");
	mdelay(2000);
	return begonia_do_reboot("normal");
}
