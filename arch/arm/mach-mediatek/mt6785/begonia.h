/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __BEGONIA_H__
#define __BEGONIA_H__

#include <linux/types.h>
#include <stdbool.h>

#define MT6785_FB_WIDTH		1080U
#define MT6785_FB_HEIGHT	2340U
#define BEGONIA_MAX_EFI_ENTRIES	6

struct udevice;

struct mt6785_bank {
	u64 addr;
	u64 size;
};

struct mt6785_rmem {
	u64 addr;
	u64 size;
	char name[64];
};

struct begonia_efi_entry {
	int part;
	char path[96];
	char label[28];
	u32 size;
};

/* Exported from init.c */
extern struct mt6785_bank mt6785_banks[];
extern unsigned int mt6785_n_banks;
extern struct mt6785_rmem mt6785_rmem[];
extern unsigned int mt6785_n_rmem;
extern bool mt6785_from_lk;
extern u64 mt6785_lk_fdt_addr;
extern u64 mt6785_fb_base;
extern u32 mt6785_fb_stride;
extern u32 mt6785_fb_source;
extern u64 mt6785_raw_cntfrq;

/* Exported from board.c */
struct udevice *begonia_get_pmic(void);
void begonia_read_keys(struct udevice *pmic, bool *vol_up, bool *vol_dn,
		       bool *pwr, u32 *raw_kpd, int *raw_top);
void begonia_wait_any_key(const char *prompt);
void begonia_screen_header(const char *title);
int begonia_do_reboot(const char *mode);

/* Exported from begonia_sd_efi.c */
extern int begonia_mt6360_id;
extern int begonia_mt6360_ldo_ok;
extern bool begonia_sd_ready;
extern u64 begonia_sd_size_mb;
extern struct begonia_efi_entry begonia_efi_list[BEGONIA_MAX_EFI_ENTRIES];
extern int begonia_efi_count;
extern int begonia_linux_part;
extern bool begonia_linux_found;

void begonia_sd_hw_init(void);
void begonia_usb_hw_init(void);
int begonia_sd_gpio_cd(void);
int begonia_scan_sd_efi(bool verbose);
void begonia_rebuild_bootmenu(void);
int cmd_begonia_efiscan(void);
int cmd_begonia_bootefi(int part, const char *path);
int cmd_begonia_bootlinux(int part);
int cmd_begonia_usbhost(void);
int cmd_begonia_bootmgr(void);

/* Exported from begonia_shell.c */
int cmd_begonia_shell(void);

#endif /* __BEGONIA_H__ */
