// SPDX-License-Identifier: GPL-2.0+
/*
 * Second-stage U-Boot SoC init for MediaTek MT6785 (Xiaomi Redmi Note 8 Pro / begonia).
 * Chainloaded from MediaTek LK via Android boot.img v2 (fastboot boot).
 */

#include <dm.h>
#include <env.h>
#include <fdtdec.h>
#include <fdt_support.h>
#include <init.h>
#include <lmb.h>
#include <log.h>
#include <asm/armv8/mmu.h>
#include <asm/io.h>
#include <asm/system.h>
#include <linux/bitops.h>
#include <linux/byteorder/generic.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/string.h>

DECLARE_GLOBAL_DATA_PTR;

#define MT6785_MAX_RMEM		64
#define MT6785_RMEM_NAME_LEN	64

#define MT6785_FB_DEFAULT_BASE	0x7d9b0000ULL
#define MT6785_FB_DEFAULT_VRAM	0x02250000ULL
#define MT6785_FB_WIDTH		1080U
#define MT6785_FB_HEIGHT	2340U
#define MT6785_FB_DEFAULT_STRIDE 4352U
#define MT6785_FB_MIN_FRAME	0x009b7000ULL

struct mt6785_bank {
	u64 addr;
	u64 size;
};

struct mt6785_rmem {
	u64 addr;
	u64 size;
	char name[MT6785_RMEM_NAME_LEN];
};

/*
 * Safe MT6785 MMU memory map:
 * - Skips ADSP (0x56000000), TrustZone ATF/TEE (0x70000000-0x75200000),
 *   Modem (0x8c000000-0xbc000000), and VPU (0xbd1f0000-0xbfc00000) so
 *   speculative prefetching never triggers EMI-MPU SError faults.
 * - Maps the live framebuffer VRAM (0x7d800000-0x7fe00000) as MT_NORMAL_NC
 *   (non-cacheable) so every pixel write reaches DSI scanout RAM immediately.
 */
static struct mm_region mt6785_mem_map[] = {
	{
		/* MMIO: GIC, TOPRGU, APXGPT, PWRAP, Keypad, DISP, UFS, MMC */
		.virt = 0x00000000UL,
		.phys = 0x00000000UL,
		.size = 0x20000000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) |
			 PTE_BLOCK_NON_SHARE |
			 PTE_BLOCK_PXN | PTE_BLOCK_UXN,
	}, {
		/* Lower DDR: initial load (0x40080000), loadaddr (0x48000000), LK FDT (0x4bc80000) */
		.virt = 0x40000000UL,
		.phys = 0x40000000UL,
		.size = 0x10000000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_OUTER_SHARE,
	}, {
		/* Framebuffer VRAM (0x7d9b0000..0x7fc00000): Non-Cacheable */
		.virt = 0x7d800000UL,
		.phys = 0x7d800000UL,
		.size = 0x02600000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL_NC) |
			 PTE_BLOCK_OUTER_SHARE |
			 PTE_BLOCK_PXN | PTE_BLOCK_UXN,
	}, {
		/* Clean contiguous 1 GB upper DDR for relocated U-Boot (ram_top=0xf0000000) */
		.virt = 0xc0000000UL,
		.phys = 0xc0000000UL,
		.size = 0x3fe00000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_OUTER_SHARE,
	}, {
		/* List terminator */
	}
};

struct mm_region *mem_map = mt6785_mem_map;

struct mt6785_bank mt6785_banks[CONFIG_NR_DRAM_BANKS] __section(".data");
unsigned int mt6785_n_banks __section(".data");
struct mt6785_rmem mt6785_rmem[MT6785_MAX_RMEM] __section(".data");
unsigned int mt6785_n_rmem __section(".data");
bool mt6785_from_lk __section(".data");
u64 mt6785_lk_fdt_addr __section(".data") = 0;

u64 mt6785_fb_base __section(".data") = MT6785_FB_DEFAULT_BASE;
u64 mt6785_fb_vram_base __section(".data") = MT6785_FB_DEFAULT_BASE;
u64 mt6785_fb_vram_size __section(".data") = MT6785_FB_DEFAULT_VRAM;
u32 mt6785_fb_stride __section(".data") = MT6785_FB_DEFAULT_STRIDE;
u32 mt6785_fb_source __section(".data") = 0;
u64 mt6785_raw_cntfrq __section(".data") = 0;

/* Reserve ample page tables (256 KB) */
u64 get_page_table_size(void)
{
	return 0x40000;
}

static void mt6785_add_rmem(const char *name, u64 addr, u64 size)
{
	if (!size || mt6785_n_rmem >= MT6785_MAX_RMEM)
		return;
	if (addr + size < addr)
		return;

	mt6785_rmem[mt6785_n_rmem].addr = addr;
	mt6785_rmem[mt6785_n_rmem].size = size;
	strlcpy(mt6785_rmem[mt6785_n_rmem].name, name, MT6785_RMEM_NAME_LEN);
	mt6785_n_rmem++;
}

static int mt6785_parse_lk_memory(const void *prev)
{
	int root = fdt_path_offset(prev, "/");
	int memory;

	if (root < 0)
		return root;

	memory = fdt_path_offset(prev, "/memory");
	if (memory < 0)
		memory = fdt_path_offset(prev, "/memory@40000000");
	if (memory < 0)
		return memory;

	while (mt6785_n_banks < CONFIG_NR_DRAM_BANKS) {
		fdt_size_t size;
		fdt_addr_t addr = fdtdec_get_addr_size_auto_parent(prev, root, memory,
								   "reg", mt6785_n_banks,
								   &size, false);
		if (addr == FDT_ADDR_T_NONE || !size)
			break;

		mt6785_banks[mt6785_n_banks].addr = addr;
		mt6785_banks[mt6785_n_banks].size = size;
		mt6785_n_banks++;
	}

	return mt6785_n_banks ? 0 : -EINVAL;
}

static void mt6785_parse_lk_reserved(const void *prev)
{
	int rmem = fdt_path_offset(prev, "/reserved-memory");
	int node;

	if (rmem < 0)
		return;

	fdt_for_each_subnode(node, prev, rmem) {
		const char *name = fdt_get_name(prev, node, NULL);
		fdt_size_t size;
		fdt_addr_t addr;

		if (!name || mt6785_n_rmem >= MT6785_MAX_RMEM)
			break;

		addr = fdtdec_get_addr_size_auto_parent(prev, rmem, node,
							"reg", 0, &size, false);
		if (addr == FDT_ADDR_T_NONE || !size)
			continue;

		mt6785_add_rmem(name, addr, size);
	}
}

static void mt6785_detect_fb(const void *prev)
{
	int chosen;

	if (!prev)
		return;

	chosen = fdt_path_offset(prev, "/chosen");
	if (chosen < 0)
		return;

	int len = 0;
	const __le32 *tag = fdt_getprop(prev, chosen, "atag,videolfb", &len);

	if (tag && len >= 20) {
		u64 base = ((u64)le32_to_cpu(tag[1]) << 32) |
			   (u64)le32_to_cpu(tag[0]);
		u64 vsize = (u64)le32_to_cpu(tag[4]);

		if (base >= 0x40000000ULL && base < 0xf0000000ULL &&
		    vsize >= MT6785_FB_MIN_FRAME && vsize <= 0x08000000ULL) {
			mt6785_fb_vram_base = base;
			mt6785_fb_vram_size = vsize;
			mt6785_fb_base = base;
			mt6785_fb_source = 1;
		}
	}
}

static void mt6785_fix_mem_map(void)
{
	/* Keep entry 2 aligned to 2 MB covering the detected live framebuffer */
	u64 fb_start = ALIGN_DOWN(mt6785_fb_vram_base, SZ_2M);
	u64 fb_end = ALIGN(mt6785_fb_vram_base + mt6785_fb_vram_size, SZ_2M);

	if (fb_start >= 0x75200000ULL && fb_end <= 0xc0000000ULL && fb_end > fb_start) {
		mt6785_mem_map[2].virt = fb_start;
		mt6785_mem_map[2].phys = fb_start;
		mt6785_mem_map[2].size = fb_end - fb_start;
	}
}

int dram_init(void)
{
	const void *prev = (const void *)get_prev_bl_fdt_addr();
	phys_size_t total = 0;

	mt6785_n_banks = 0;
	mt6785_n_rmem = 0;
	mt6785_from_lk = false;
	mt6785_lk_fdt_addr = 0;

	if ((ulong)prev >= CONFIG_MTK_MEM_MAP_DDR_BASE_PHY &&
	    (ulong)prev < CONFIG_MTK_MEM_MAP_DDR_BASE_PHY + CONFIG_MTK_MEM_MAP_DDR_SIZE &&
	    !fdt_check_header(prev)) {
		mt6785_lk_fdt_addr = (u64)(uintptr_t)prev;
		if (!mt6785_parse_lk_memory(prev)) {
			mt6785_from_lk = true;
			mt6785_parse_lk_reserved(prev);
			mt6785_detect_fb(prev);
		}
	}

	if (!mt6785_n_banks) {
		mt6785_banks[0].addr = CONFIG_MTK_MEM_MAP_DDR_BASE_PHY;
		mt6785_banks[0].size = 0xc0000000ULL;
		mt6785_n_banks = 1;
		mt6785_add_rmem("atf-tee-fallback", 0x70000000ULL, 0x05200000ULL);
		mt6785_add_rmem("framebuffer-fallback", mt6785_fb_vram_base, mt6785_fb_vram_size);
	}

	for (unsigned int i = 0; i < mt6785_n_banks; i++)
		total += mt6785_banks[i].size;

	gd->ram_base = (unsigned long)mt6785_banks[0].addr;
	gd->ram_size = total;

	return 0;
}

int dram_init_banksize(void)
{
	void *fdt = (void *)gd->fdt_blob;
	int fb;

	for (unsigned int i = 0; i < CONFIG_NR_DRAM_BANKS; i++) {
		if (i < mt6785_n_banks) {
			gd->dram[i].start = mt6785_banks[i].addr;
			gd->dram[i].size = mt6785_banks[i].size;
		} else {
			gd->dram[i].start = 0;
			gd->dram[i].size = 0;
		}
	}

	mt6785_fix_mem_map();

	fb = fdt_path_offset(fdt, "/chosen/framebuffer@7d9b0000");
	if (fb >= 0) {
		u64 fb_size = ALIGN((u64)mt6785_fb_stride * (u64)MT6785_FB_HEIGHT, SZ_4K);
		fdt32_t cells[4] = {
			cpu_to_fdt32(upper_32_bits(mt6785_fb_base)),
			cpu_to_fdt32(lower_32_bits(mt6785_fb_base)),
			cpu_to_fdt32(upper_32_bits(fb_size)),
			cpu_to_fdt32(lower_32_bits(fb_size)),
		};

		fdt_setprop_inplace(fdt, fb, "reg", cells, sizeof(cells));
		fdt_setprop_inplace_u32(fdt, fb, "stride", mt6785_fb_stride);
	}

	return 0;
}

phys_addr_t board_get_usable_ram_top(phys_size_t total_size)
{
	if (gd->ram_top > 0xf0000000ULL)
		return 0xf0000000ULL;

	return gd->ram_top;
}

void lmb_arch_add_memory(void)
{
	/*
	 * Expose ONLY the two safe, MMU-mapped MT_NORMAL DRAM windows to LMB
	 * and EFI_LOADER:
	 *   Window 1: 0x40000000..0x50000000 (256 MB lower DDR)
	 *   Window 2: 0xc0000000..0xf0000000 (768 MB upper DDR)
	 * This guarantees neither U-Boot nor EFI ever allocates from unmapped
	 * holes, ATF/TEE (0x70000000), ADSP (0x56000000), Modem (0x8c000000),
	 * VPU (0xbd1f0000), or VRAM (0x7d800000).
	 */
	const u64 w1_start = 0x40000000ULL, w1_end = 0x50000000ULL;
	const u64 w2_start = 0xc0000000ULL, w2_end = 0xf0000000ULL;

	lmb_add(w1_start, w1_end - w1_start);
	lmb_add(w2_start, w2_end - w2_start);

	for (unsigned int i = 0; i < mt6785_n_rmem; i++) {
		u64 s = mt6785_rmem[i].addr;
		u64 e = s + mt6785_rmem[i].size;

		if (e <= s)
			continue;

		/* Clamp against Window 1 */
		if (s < w1_end && e > w1_start) {
			phys_addr_t rs = max(s, w1_start);
			phys_size_t rsz = min(e, w1_end) - rs;

			lmb_alloc_mem(LMB_MEM_ALLOC_ADDR, 0, &rs, rsz, LMB_NOMAP);
		}
		/* Clamp against Window 2 */
		if (s < w2_end && e > w2_start) {
			phys_addr_t rs = max(s, w2_start);
			phys_size_t rsz = min(e, w2_end) - rs;

			lmb_alloc_mem(LMB_MEM_ALLOC_ADDR, 0, &rs, rsz, LMB_NOMAP);
		}
	}

	/* Protect LK FDT in lower DDR so we can inspect/pass it anytime */
	if (mt6785_lk_fdt_addr >= w1_start && mt6785_lk_fdt_addr < w1_end) {
		phys_addr_t fdt_p = ALIGN_DOWN(mt6785_lk_fdt_addr, SZ_4K);
		phys_size_t fdt_sz = SZ_256K;

		if (fdt_p + fdt_sz > w1_end)
			fdt_sz = w1_end - fdt_p;
		lmb_alloc_mem(LMB_MEM_ALLOC_ADDR, 0, &fdt_p, fdt_sz, LMB_NOOVERWRITE);
	}
}

int ft_system_setup(void *blob, struct bd_info *bd)
{
	u64 start[CONFIG_NR_DRAM_BANKS];
	u64 size[CONFIG_NR_DRAM_BANKS];
	int banks = 0;
	int rmem, root, ret;

	for (unsigned int i = 0; i < CONFIG_NR_DRAM_BANKS; i++) {
		if (!gd->dram[i].size)
			break;
		start[i] = gd->dram[i].start;
		size[i] = gd->dram[i].size;
		banks++;
	}

	if (!banks)
		return -ENOENT;

	ret = fdt_fixup_memory_banks(blob, start, size, banks);
	if (ret)
		return ret;

	root = fdt_path_offset(blob, "/");
	if (root < 0)
		return 0;

	rmem = fdt_path_offset(blob, "/reserved-memory");
	if (rmem < 0) {
		rmem = fdt_add_subnode(blob, root, "reserved-memory");
		if (rmem < 0)
			return 0;
		fdt_setprop_u32(blob, rmem, "#address-cells", 2);
		fdt_setprop_u32(blob, rmem, "#size-cells", 2);
		fdt_setprop_empty(blob, rmem, "ranges");
	}

	for (unsigned int i = 0; i < mt6785_n_rmem; i++) {
		int node = fdt_add_subnode(blob, rmem, mt6785_rmem[i].name);

		if (node < 0)
			continue;
		fdt32_t cells[4] = {
			cpu_to_fdt32(upper_32_bits(mt6785_rmem[i].addr)),
			cpu_to_fdt32(lower_32_bits(mt6785_rmem[i].addr)),
			cpu_to_fdt32(upper_32_bits(mt6785_rmem[i].size)),
			cpu_to_fdt32(lower_32_bits(mt6785_rmem[i].size)),
		};
		fdt_setprop(blob, node, "reg", cells, sizeof(cells));
		fdt_setprop_empty(blob, node, "no-map");
	}

	return 0;
}

int mach_cpu_init(void)
{
	u64 cntfrq = 0;

	/* Disarm LK TOPRGU watchdog early (0x10007000, key 0x22<<24, clear EN bit 0) */
	clrsetbits_le32((void __iomem *)0x10007000UL, BIT(0), 0x22U << 24);

	/* Ensure ARM generic timer frequency is never 0 (MT6785 = 13 MHz) */
	asm volatile("mrs %0, cntfrq_el0" : "=r" (cntfrq));
	mt6785_raw_cntfrq = cntfrq;
	gd->arch.timer_rate_hz = cntfrq ? (unsigned long)cntfrq : 13000000UL;

	return 0;
}

#if !CONFIG_IS_ENABLED(SYSRESET)
void reset_cpu(void)
{
	psci_system_reset();
}
#endif

int print_cpuinfo(void)
{
	printf("CPU:   MediaTek MT6785 (Helio G90T) - Xiaomi Redmi Note 8 Pro (begonia)\n");
	printf("FB:    0x%08llx (stride %u, src=%u, lk_fdt=%u, rmem=%u, cntfrq=%llu)\n",
	       mt6785_fb_base, mt6785_fb_stride, mt6785_fb_source,
	       mt6785_from_lk, mt6785_n_rmem, mt6785_raw_cntfrq);
	return 0;
}
