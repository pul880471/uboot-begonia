// SPDX-License-Identifier: GPL-2.0+
/*
 * Interactive U-Boot Shell with Button-Navigated On-Screen Virtual Keyboard
 * for Xiaomi Redmi Note 8 Pro (begonia / MediaTek MT6785).
 */

#include <ansi.h>
#include <command.h>
#include <console.h>
#include <env.h>
#include <stdio_dev.h>
#include <video_font_24x44.h>
#include <watchdog.h>
#include <asm/global_data.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include "begonia.h"

DECLARE_GLOBAL_DATA_PTR;

/* Color palette (opaque ARGB8888: 0xffRRGGBB required by MT6785 DISP_OVL0) */
#define COL_BG			0xff0d1117U
#define COL_PANEL		0xff161b22U
#define COL_HEADER		0xff1f6febU
#define COL_BORDER		0xff30363dU
#define COL_ROW_ACT		0xfff0883eU
#define COL_ROW_KEYMODE		0xff388bfdU
#define COL_KEY_BG		0xff21262dU
#define COL_KEY_ROW_BG		0xff2d333bU
#define COL_KEY_SEL		0xff1f6febU
#define COL_KEY_FLASH		0xff2ea043U
#define COL_KEY_RUN		0xff238636U
#define COL_KEY_EXIT		0xffb62324U
#define COL_KEY_PRESET		0xff1f2937U
#define COL_TEXT		0xffe6edf3U
#define COL_TEXT_CMD		0xff58a6ffU
#define COL_TEXT_OK		0xff3fb950U
#define COL_TEXT_ERR		0xfff85149U
#define COL_TEXT_DIM		0xff8b949eU
#define COL_WHITE		0xffffffffU

/* Layout geometry on 1080 x 2340 portrait screen */
#define HDR_Y			80
#define HDR_H			64
#define TERM_Y			152
#define TERM_H			1000
#define TERM_LINE_H		46
#define TERM_VIS_LINES		21
#define TERM_MAX_COLS		43
#define TERM_HIST_MAX		128

#define PROMPT_Y		1164
#define PROMPT_H		108
#define HINT_Y			1280
#define HINT_H			52
#define KB_Y			1344
#define KB_ROWS			6
#define KB_ROW_H		136
#define KB_ROW_GAP		14

#define CMD_MAX_LEN		120

enum term_col_tag {
	TCOL_NORMAL = 0,
	TCOL_CMD,
	TCOL_OK,
	TCOL_ERR,
	TCOL_DIM,
};

struct vkey_def {
	const char *label;
	const char *insert;	/* text to insert, or preset command */
	u8 action;		/* 0=char, 1=preset, 2=sym, 3=del, 4=clr, 5=run, 6=exit, 7=pgup, 8=pgdn */
};

enum vkey_act {
	ACT_CHAR = 0,
	ACT_PRESET,
	ACT_SYM,
	ACT_DEL,
	ACT_CLR,
	ACT_RUN,
	ACT_EXIT,
	ACT_PGUP,
	ACT_PGDN,
};

static const struct vkey_def kb_row0[6] = {
	{ "help",  "help",            ACT_PRESET },
	{ "mmc",   "mmc info",        ACT_PRESET },
	{ "ls sd", "ls mmc 0:1 /",    ACT_PRESET },
	{ "efi",   "begonia efiscan", ACT_PRESET },
	{ "PGUP",  NULL,              ACT_PGUP   },
	{ "PGDN",  NULL,              ACT_PGDN   },
};

static const struct vkey_def kb_rows_lower[4][10] = {
	{
		{"1","1",0},{"2","2",0},{"3","3",0},{"4","4",0},{"5","5",0},
		{"6","6",0},{"7","7",0},{"8","8",0},{"9","9",0},{"0","0",0},
	}, {
		{"q","q",0},{"w","w",0},{"e","e",0},{"r","r",0},{"t","t",0},
		{"y","y",0},{"u","u",0},{"i","i",0},{"o","o",0},{"p","p",0},
	}, {
		{"a","a",0},{"s","s",0},{"d","d",0},{"f","f",0},{"g","g",0},
		{"h","h",0},{"j","j",0},{"k","k",0},{"l","l",0},{"/","/",0},
	}, {
		{"z","z",0},{"x","x",0},{"c","c",0},{"v","v",0},{"b","b",0},
		{"n","n",0},{"m","m",0},{".",".",0},{"-","-",0},{"_","_",0},
	},
};

static const struct vkey_def kb_rows_sym[4][10] = {
	{
		{"!","!",0},{"@","@",0},{"#","#",0},{"$","$",0},{"%","%",0},
		{"^","^",0},{"&","&",0},{"*","*",0},{"(","(",0},{")",")",0},
	}, {
		{"Q","Q",0},{"W","W",0},{"E","E",0},{"R","R",0},{"T","T",0},
		{"Y","Y",0},{"U","U",0},{"I","I",0},{"O","O",0},{"P","P",0},
	}, {
		{"A","A",0},{"S","S",0},{"D","D",0},{"F","F",0},{"G","G",0},
		{"H","H",0},{"J","J",0},{"K","K",0},{"L","L",0},{":",":",0},
	}, {
		{"Z","Z",0},{"X","X",0},{"C","C",0},{"V","V",0},{"B","B",0},
		{"N","N",0},{"M","M",0},{"=","=",0},{"+","+","0"[0]-'0'},{";",";",0},
	},
};

static const struct vkey_def kb_row5_lower[6] = {
	{ "SYM",  NULL, ACT_SYM  },
	{ "SPC",  " ",  ACT_CHAR },
	{ "DEL",  NULL, ACT_DEL  },
	{ "CLR",  NULL, ACT_CLR  },
	{ "RUN",  NULL, ACT_RUN  },
	{ "EXIT", NULL, ACT_EXIT },
};

static const struct vkey_def kb_row5_sym[6] = {
	{ "abc",  NULL, ACT_SYM  },
	{ "SPC",  " ",  ACT_CHAR },
	{ "DEL",  NULL, ACT_DEL  },
	{ "CLR",  NULL, ACT_CLR  },
	{ "RUN",  NULL, ACT_RUN  },
	{ "EXIT", NULL, ACT_EXIT },
};

/* Terminal ring buffer */
static char term_lines[TERM_HIST_MAX][TERM_MAX_COLS + 1];
static u8 term_tags[TERM_HIST_MAX];
static int term_count;
static int term_scroll;

/* Direct MT_NORMAL_NC framebuffer drawing primitives */
static inline u32 fb_stride_px(void)
{
	return mt6785_fb_stride / 4;
}

static void fb_rect(int x, int y, int w, int h, u32 col)
{
	volatile u32 *fb = (volatile u32 *)(uintptr_t)mt6785_fb_base;
	u32 sp = fb_stride_px();

	if (x < 0) {
		w += x;
		x = 0;
	}
	if (y < 0) {
		h += y;
		y = 0;
	}
	if (x + w > (int)MT6785_FB_WIDTH)
		w = (int)MT6785_FB_WIDTH - x;
	if (y + h > (int)MT6785_FB_HEIGHT)
		h = (int)MT6785_FB_HEIGHT - y;
	if (w <= 0 || h <= 0)
		return;

	for (int r = 0; r < h; r++) {
		volatile u32 *row = fb + (size_t)(y + r) * sp + x;

		for (int c = 0; c < w; c++)
			row[c] = col;
	}
}

static void fb_border(int x, int y, int w, int h, int t, u32 col)
{
	fb_rect(x, y, w, t, col);
	fb_rect(x, y + h - t, w, t, col);
	fb_rect(x, y, t, h, col);
	fb_rect(x + w - t, y, t, h, col);
}

static void fb_draw_char(int x, int y, unsigned char ch, u32 fg, u32 bg)
{
	volatile u32 *fb = (volatile u32 *)(uintptr_t)mt6785_fb_base;
	u32 sp = fb_stride_px();
	const unsigned char *glyph = video_fontdata_24x44 + (size_t)ch * 132U;

	if (x < 0 || y < 0 || x + 24 > (int)MT6785_FB_WIDTH ||
	    y + 44 > (int)MT6785_FB_HEIGHT)
		return;

	for (int row = 0; row < 44; row++) {
		volatile u32 *dst = fb + (size_t)(y + row) * sp + x;
		const unsigned char *g = glyph + row * 3;

		for (int b = 0; b < 3; b++) {
			unsigned char bits = g[b];

			for (int bit = 0; bit < 8; bit++) {
				*dst++ = (bits & 0x80) ? fg : bg;
				bits <<= 1;
			}
		}
	}
}

static void fb_draw_str(int x, int y, const char *s, u32 fg, u32 bg)
{
	while (*s) {
		if (x + 24 > (int)MT6785_FB_WIDTH)
			break;
		fb_draw_char(x, y, (unsigned char)*s++, fg, bg);
		x += 24;
	}
}

static u32 tag_to_color(u8 tag)
{
	switch (tag) {
	case TCOL_CMD: return COL_TEXT_CMD;
	case TCOL_OK:  return COL_TEXT_OK;
	case TCOL_ERR: return COL_TEXT_ERR;
	case TCOL_DIM: return COL_TEXT_DIM;
	default:       return COL_TEXT;
	}
}

static void term_push_line(const char *line, u8 tag)
{
	if (term_count >= TERM_HIST_MAX) {
		memmove(&term_lines[0], &term_lines[1],
			(TERM_HIST_MAX - 1) * sizeof(term_lines[0]));
		memmove(&term_tags[0], &term_tags[1], TERM_HIST_MAX - 1);
		term_count = TERM_HIST_MAX - 1;
	}
	strlcpy(term_lines[term_count], line, sizeof(term_lines[0]));
	term_tags[term_count] = tag;
	term_count++;
}

static void term_append_wrapped(const char *text, u8 tag)
{
	char line[TERM_MAX_COLS + 1];
	int pos = 0;
	const char *p = text;

	if (!*p) {
		term_push_line("", tag);
		return;
	}

	while (*p) {
		unsigned char c = (unsigned char)*p++;

		/* Skip simple ANSI CSI sequences if any command emits them */
		if (c == 0x1b && *p == '[') {
			p++;
			while (*p && !((*p >= 'A' && *p <= 'Z') ||
				       (*p >= 'a' && *p <= 'z')))
				p++;
			if (*p)
				p++;
			continue;
		}
		if (c == '\r')
			continue;
		if (c == '\t') {
			int sp = 4 - (pos % 4);

			while (sp-- > 0 && pos < TERM_MAX_COLS)
				line[pos++] = ' ';
			continue;
		}
		if (c == '\n') {
			line[pos] = '\0';
			term_push_line(line, tag);
			pos = 0;
			continue;
		}
		if (c < 0x20 || c > 0x7e)
			c = ' ';

		line[pos++] = (char)c;
		if (pos >= TERM_MAX_COLS) {
			line[pos] = '\0';
			term_push_line(line, tag);
			pos = 0;
		}
	}

	if (pos > 0) {
		line[pos] = '\0';
		term_push_line(line, tag);
	}
}

static void term_clear(void)
{
	term_count = 0;
	term_scroll = 0;
}

static void shell_draw_header(void)
{
	char title[44];

	fb_rect(0, 0, MT6785_FB_WIDTH, HDR_Y, COL_BG);
	fb_rect(0, HDR_Y, MT6785_FB_WIDTH, HDR_H, COL_HEADER);

	if (term_scroll > 0)
		snprintf(title, sizeof(title), "BEGONIA SHELL  [SCROLL -%d]", term_scroll);
	else
		snprintf(title, sizeof(title), "BEGONIA U-BOOT SHELL");

	int tx = ((int)MT6785_FB_WIDTH - (int)strlen(title) * 24) / 2;

	fb_draw_str(tx, HDR_Y + 10, title, COL_WHITE, COL_HEADER);
}

static void shell_draw_terminal(void)
{
	fb_rect(0, TERM_Y, MT6785_FB_WIDTH, TERM_H, COL_BG);

	int max_scroll = (term_count > TERM_VIS_LINES) ? (term_count - TERM_VIS_LINES) : 0;

	if (term_scroll > max_scroll)
		term_scroll = max_scroll;
	if (term_scroll < 0)
		term_scroll = 0;

	int end_idx = term_count - term_scroll;
	int start_idx = end_idx - TERM_VIS_LINES;

	if (start_idx < 0)
		start_idx = 0;

	int y = TERM_Y + 8;

	for (int i = start_idx; i < end_idx; i++) {
		fb_draw_str(24, y, term_lines[i], tag_to_color(term_tags[i]), COL_BG);
		y += TERM_LINE_H;
	}
}

static void shell_draw_prompt(const char *cmdbuf)
{
	char vis[44];
	size_t len = strlen(cmdbuf);
	const char *src = cmdbuf;

	/* Keep last 38 chars visible inside prompt box */
	if (len > 38)
		src = cmdbuf + (len - 38);

	snprintf(vis, sizeof(vis), "=> %s_", src);

	fb_rect(0, PROMPT_Y - 4, MT6785_FB_WIDTH, PROMPT_H + 8, COL_BG);
	fb_rect(12, PROMPT_Y, MT6785_FB_WIDTH - 24, PROMPT_H, COL_PANEL);
	fb_border(12, PROMPT_Y, MT6785_FB_WIDTH - 24, PROMPT_H, 3, COL_ROW_KEYMODE);
	fb_draw_str(28, PROMPT_Y + 32, vis, COL_WHITE, COL_PANEL);
}

static void shell_draw_hint(bool key_mode)
{
	const char *msg = key_mode ?
		"KEY: Vol+/- Geser | Pwr:Ketik | Hold:Row" :
		"ROW: Vol+/- Baris | Pwr:Masuk | V+V-:Exit";
	u32 fg = key_mode ? COL_TEXT_CMD : COL_ROW_ACT;
	int tx = ((int)MT6785_FB_WIDTH - (int)strlen(msg) * 24) / 2;

	fb_rect(0, HINT_Y, MT6785_FB_WIDTH, HINT_H, COL_BG);
	fb_draw_str(tx, HINT_Y + 4, msg, fg, COL_BG);
}

static const struct vkey_def *kb_get_row(int row, bool sym, int *ncols)
{
	if (row == 0) {
		*ncols = 6;
		return kb_row0;
	}
	if (row == 5) {
		*ncols = 6;
		return sym ? kb_row5_sym : kb_row5_lower;
	}
	*ncols = 10;
	return sym ? kb_rows_sym[row - 1] : kb_rows_lower[row - 1];
}

static void shell_draw_keyboard(int cur_row, int cur_col, bool key_mode,
				bool sym, bool flash_active)
{
	fb_rect(0, KB_Y - 6, MT6785_FB_WIDTH, MT6785_FB_HEIGHT - (KB_Y - 6), COL_BG);

	for (int r = 0; r < KB_ROWS; r++) {
		int ncols = 0;
		const struct vkey_def *keys = kb_get_row(r, sym, &ncols);
		int ry = KB_Y + r * (KB_ROW_H + KB_ROW_GAP);
		int gap = 6;
		int margin = 12;
		int kw = ((int)MT6785_FB_WIDTH - margin * 2 - gap * (ncols - 1)) / ncols;
		bool is_act_row = (r == cur_row);

		if (is_act_row) {
			u32 rcol = key_mode ? COL_ROW_KEYMODE : COL_ROW_ACT;

			fb_border(margin - 6, ry - 5,
				  (int)MT6785_FB_WIDTH - (margin - 6) * 2,
				  KB_ROW_H + 10, 4, rcol);
		}

		for (int c = 0; c < ncols; c++) {
			int kx = margin + c * (kw + gap);
			u32 bg = COL_KEY_BG;
			u32 fg = COL_TEXT;
			u32 bdr = COL_BORDER;

			if (r == 0)
				bg = COL_KEY_PRESET;
			if (keys[c].action == ACT_RUN)
				bg = COL_KEY_RUN;
			else if (keys[c].action == ACT_EXIT)
				bg = COL_KEY_EXIT;
			else if (is_act_row && !key_mode)
				bg = COL_KEY_ROW_BG;

			if (is_act_row && key_mode && c == cur_col) {
				bg = flash_active ? COL_KEY_FLASH : COL_KEY_SEL;
				fg = COL_WHITE;
				bdr = COL_WHITE;
			}

			fb_rect(kx, ry, kw, KB_ROW_H, bg);
			fb_border(kx, ry, kw, KB_ROW_H, 2, bdr);

			const char *lbl = keys[c].label;
			int lw = (int)strlen(lbl) * 24;
			int tx = kx + (kw - lw) / 2;
			int ty = ry + (KB_ROW_H - 44) / 2;

			fb_draw_str(tx, ty, lbl, fg, bg);
		}
	}

	asm volatile("dsb sy" ::: "memory");
}

static void shell_draw_all(const char *cmdbuf, int cur_row, int cur_col,
			   bool key_mode, bool sym)
{
	shell_draw_header();
	shell_draw_terminal();
	shell_draw_prompt(cmdbuf);
	shell_draw_hint(key_mode);
	shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);
}

static bool cmd_is_fullscreen(const char *cmd)
{
	return !strncmp(cmd, "bootmenu", 8) ||
	       !strncmp(cmd, "bootefi", 7) ||
	       !strncmp(cmd, "reset", 5) ||
	       !strncmp(cmd, "poweroff", 8) ||
	       !strncmp(cmd, "begonia info", 12) ||
	       !strncmp(cmd, "begonia keytest", 15) ||
	       !strncmp(cmd, "begonia memmap", 14) ||
	       !strncmp(cmd, "begonia lkinfo", 14) ||
	       !strncmp(cmd, "begonia lcdtest", 15) ||
	       !strncmp(cmd, "begonia dm", 10) ||
	       !strncmp(cmd, "begonia efiscan", 15) ||
	       !strncmp(cmd, "begonia bootefi", 15) ||
	       !strncmp(cmd, "begonia bootlinux", 17) ||
	       !strncmp(cmd, "begonia bootmgr", 15) ||
	       !strncmp(cmd, "begonia usbhost", 15) ||
	       !strncmp(cmd, "begonia reboot", 14) ||
	       !strncmp(cmd, "begonia poweroff", 16);
}

static bool shell_exec_cmd(const char *raw_cmd)
{
	char cmd[CMD_MAX_LEN + 1];
	char echo_line[TERM_MAX_COLS + 1];
	char line_buf[256];
	int ret;

	/* Trim leading whitespace */
	while (*raw_cmd == ' ')
		raw_cmd++;
	strlcpy(cmd, raw_cmd, sizeof(cmd));

	if (!cmd[0])
		return false;

	if (!strcmp(cmd, "exit") || !strcmp(cmd, "quit"))
		return true;

	if (!strcmp(cmd, "clear") || !strcmp(cmd, "cls")) {
		term_clear();
		return false;
	}

	snprintf(echo_line, sizeof(echo_line), "=> %s", cmd);
	term_append_wrapped(echo_line, TCOL_CMD);
	term_scroll = 0;

	if (cmd_is_fullscreen(cmd)) {
		puts(ANSI_CLEAR_CONSOLE);
		printf(ANSI_CURSOR_POSITION, 1, 1);
		ret = run_command(cmd, 0);
		if (ret)
			term_append_wrapped("[command returned error]", TCOL_ERR);
		else
			term_append_wrapped("[done]", TCOL_OK);
		return false;
	}

	/* Capture output silently without scribbling over virtual keyboard */
	console_record_reset_enable();
	gd->flags |= GD_FLG_SILENT;
	ret = run_command(cmd, 0);
	gd->flags &= ~(GD_FLG_SILENT | GD_FLG_RECORD);

	int lines_read = 0;

	while (console_record_readline(line_buf, sizeof(line_buf)) >= 0) {
		term_append_wrapped(line_buf, TCOL_NORMAL);
		lines_read++;
		if (lines_read > 500)
			break;
	}

	if (ret != 0) {
		snprintf(line_buf, sizeof(line_buf), "[rc=%d]", ret);
		term_append_wrapped(line_buf, TCOL_ERR);
	} else if (lines_read == 0) {
		term_append_wrapped("[ok]", TCOL_OK);
	}

	return false;
}

static void wait_all_keys_released(struct udevice *pmic)
{
	bool vu, vd, pw;

	for (;;) {
		begonia_read_keys(pmic, &vu, &vd, &pw, NULL, NULL);
		if (!vu && !vd && !pw)
			break;
		schedule();
		mdelay(15);
	}
	mdelay(30);
	while (tstc())
		getchar();
}

int cmd_begonia_shell(void)
{
	struct udevice *pmic = begonia_get_pmic();
	char cmdbuf[CMD_MAX_LEN + 1] = "";
	int cur_row = 0;
	int cur_col = 0;
	bool key_mode = false;
	bool sym = false;
	bool vu, vd, pw;

	term_clear();
	term_append_wrapped("Begonia 2nd-Stage U-Boot Shell", TCOL_OK);
	term_append_wrapped("Gunakan Vol+/Vol-/Power pada Virtual KB.", TCOL_DIM);
	if (begonia_sd_ready) {
		char s[44];

		snprintf(s, sizeof(s), "SDCard OK (%llu MB), ARM64 EFI: %d",
			 begonia_sd_size_mb, begonia_efi_count);
		term_append_wrapped(s, TCOL_OK);
	} else {
		term_append_wrapped("SDCard: tidak terdeteksi (ketik: mmc rescan)", TCOL_DIM);
	}
	term_append_wrapped("Ketik 'exit' atau tahan Vol+ & Vol- = Menu.", TCOL_DIM);

	wait_all_keys_released(pmic);
	shell_draw_all(cmdbuf, cur_row, cur_col, key_mode, sym);

	for (;;) {
		struct stdio_dev *ukbd = stdio_get_by_name("usbkbd");

		/* Direct hardware USB keyboard / 2.4GHz HID dongle input */
		if (ukbd && ukbd->tstc && ukbd->getc && ukbd->tstc(ukbd)) {
			int ch = ukbd->getc(ukbd);
			bool should_exit = false;

			if (ch == '\r' || ch == '\n') {
				should_exit = shell_exec_cmd(cmdbuf);
				cmdbuf[0] = '\0';
				if (!should_exit)
					shell_draw_all(cmdbuf, cur_row, cur_col,
						       key_mode, sym);
			} else if (ch == 0x08 || ch == 0x7f) {
				size_t len = strlen(cmdbuf);

				if (len > 0)
					cmdbuf[len - 1] = '\0';
				shell_draw_prompt(cmdbuf);
			} else if (ch == 0x03) {
				cmdbuf[0] = '\0';
				shell_draw_prompt(cmdbuf);
			} else if (ch >= 0x20 && ch <= 0x7e) {
				size_t len = strlen(cmdbuf);

				if (len < CMD_MAX_LEN) {
					cmdbuf[len] = (char)ch;
					cmdbuf[len + 1] = '\0';
					shell_draw_prompt(cmdbuf);
				}
			}
			if (should_exit)
				break;
			continue;
		}

		begonia_read_keys(pmic, &vu, &vd, &pw, NULL, NULL);

		/* Vol+ and Vol- held together -> instant exit to bootmenu */
		if (vu && vd) {
			int ticks = 0;

			while (ticks < 14) {
				begonia_read_keys(pmic, &vu, &vd, &pw, NULL, NULL);
				if (!(vu && vd))
					break;
				ticks++;
				schedule();
				mdelay(20);
			}
			if (ticks >= 14)
				break;
			continue;
		}

		/* Volume Up */
		if (vu && !vd && !pw) {
			int ncols = 0;

			if (!key_mode) {
				cur_row = (cur_row + KB_ROWS - 1) % KB_ROWS;
				kb_get_row(cur_row, sym, &ncols);
				if (cur_col >= ncols)
					cur_col = ncols - 1;
			} else {
				kb_get_row(cur_row, sym, &ncols);
				cur_col = (cur_col + ncols - 1) % ncols;
			}
			shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);

			/* Wait release or auto-repeat after 320 ms */
			int hold = 0;

			while (hold < 16) {
				begonia_read_keys(pmic, &vu, &vd, &pw, NULL, NULL);
				if (!vu || vd)
					break;
				hold++;
				schedule();
				mdelay(20);
			}
			if (vu && !vd)
				mdelay(80);
			continue;
		}

		/* Volume Down */
		if (vd && !vu && !pw) {
			int ncols = 0;

			if (!key_mode) {
				cur_row = (cur_row + 1) % KB_ROWS;
				kb_get_row(cur_row, sym, &ncols);
				if (cur_col >= ncols)
					cur_col = ncols - 1;
			} else {
				kb_get_row(cur_row, sym, &ncols);
				cur_col = (cur_col + 1) % ncols;
			}
			shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);

			int hold = 0;

			while (hold < 16) {
				begonia_read_keys(pmic, &vu, &vd, &pw, NULL, NULL);
				if (!vd || vu)
					break;
				hold++;
				schedule();
				mdelay(20);
			}
			if (vd && !vu)
				mdelay(80);
			continue;
		}

		/* Power Key */
		if (pw) {
			if (!key_mode) {
				int ncols = 0;

				key_mode = true;
				kb_get_row(cur_row, sym, &ncols);
				if (cur_col >= ncols)
					cur_col = ncols - 1;
				shell_draw_hint(key_mode);
				shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);
				wait_all_keys_released(pmic);
				continue;
			}

			/* In KEY MODE: short press = type key, hold >= 320 ms = back to ROW MODE */
			int hold = 0;
			bool switched_to_row = false;

			while (pw) {
				schedule();
				mdelay(20);
				hold++;
				if (hold >= 16 && !switched_to_row) {
					key_mode = false;
					switched_to_row = true;
					shell_draw_hint(key_mode);
					shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);
				}
				begonia_read_keys(pmic, &vu, &vd, &pw, NULL, NULL);
			}

			if (switched_to_row) {
				mdelay(40);
				continue;
			}

			/* Execute short-pressed key */
			int ncols = 0;
			const struct vkey_def *keys = kb_get_row(cur_row, sym, &ncols);
			const struct vkey_def *k = &keys[cur_col];
			bool should_exit = false;

			/* Green tap flash */
			shell_draw_keyboard(cur_row, cur_col, key_mode, sym, true);
			mdelay(55);

			switch (k->action) {
			case ACT_CHAR: {
				size_t len = strlen(cmdbuf);

				if (len < CMD_MAX_LEN && k->insert) {
					cmdbuf[len] = k->insert[0];
					cmdbuf[len + 1] = '\0';
				}
				shell_draw_prompt(cmdbuf);
				shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);
				break;
			}
			case ACT_DEL: {
				size_t len = strlen(cmdbuf);

				if (len > 0)
					cmdbuf[len - 1] = '\0';
				shell_draw_prompt(cmdbuf);
				shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);
				break;
			}
			case ACT_CLR:
				if (cmdbuf[0]) {
					cmdbuf[0] = '\0';
					shell_draw_prompt(cmdbuf);
				} else {
					term_clear();
					shell_draw_header();
					shell_draw_terminal();
				}
				shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);
				break;
			case ACT_SYM:
				sym = !sym;
				shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);
				break;
			case ACT_PGUP:
				term_scroll += 12;
				shell_draw_header();
				shell_draw_terminal();
				shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);
				break;
			case ACT_PGDN:
				term_scroll -= 12;
				if (term_scroll < 0)
					term_scroll = 0;
				shell_draw_header();
				shell_draw_terminal();
				shell_draw_keyboard(cur_row, cur_col, key_mode, sym, false);
				break;
			case ACT_PRESET:
				if (k->insert) {
					should_exit = shell_exec_cmd(k->insert);
					key_mode = false;
					if (!should_exit)
						shell_draw_all(cmdbuf, cur_row, cur_col,
							       key_mode, sym);
				}
				break;
			case ACT_RUN:
				should_exit = shell_exec_cmd(cmdbuf);
				cmdbuf[0] = '\0';
				key_mode = false;
				if (!should_exit)
					shell_draw_all(cmdbuf, cur_row, cur_col,
						       key_mode, sym);
				break;
			case ACT_EXIT:
				should_exit = true;
				break;
			}

			if (should_exit)
				break;
			continue;
		}

		schedule();
		mdelay(15);
	}

	wait_all_keys_released(pmic);
	puts(ANSI_CLEAR_CONSOLE);
	return 0;
}
