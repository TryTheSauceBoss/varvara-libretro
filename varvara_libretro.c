/*
 * varvara_libretro.c — Uxn/Varvara libretro core
 *
 * Single-file implementation of the Uxn CPU and the Varvara devices
 * (system, console, screen, audio, controller, mouse, file, datetime)
 * exposed through the libretro API.
 *
 * Copyright (c) 2026, MIT License.
 * Uxn and Varvara are designed by Hundred Rabbits (Devine Lu Linvega).
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdarg.h>
#include <time.h>
#include <math.h>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/types.h>
#ifdef _WIN32
#include <direct.h>
#define MKDIR(p) _mkdir(p)
#else
#include <unistd.h>
#define MKDIR(p) mkdir((p), 0755)
#endif

#include "libretro.h"

typedef uint8_t Uint8;
typedef int8_t Sint8;
typedef uint16_t Uint16;
typedef uint32_t Uint32;

#define PEEK2(p) ((Uint16)(((p)[0] << 8) | (p)[1]))
#define POKE2(p, v) do { (p)[0] = (Uint8)((v) >> 8); (p)[1] = (Uint8)(v); } while(0)

#define RAM_BANKS 16
#define BANK_SIZE 0x10000
#define STEP_LIMIT 80000000UL
#define SCREEN_MAX 1024
#define SAMPLE_RATE 44100
#define FPS 60
#define FRAMES_PER_RUN (SAMPLE_RATE / FPS)

/* ------------------------------------------------------------------ */
/* libretro callbacks                                                  */

static retro_environment_t environ_cb;
static retro_video_refresh_t video_cb;
static retro_audio_sample_batch_t audio_batch_cb;
static retro_input_poll_t input_poll_cb;
static retro_input_state_t input_state_cb;
static retro_log_printf_t log_cb;

static void core_log(enum retro_log_level lvl, const char *fmt, ...)
{
	char buf[512];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if(log_cb)
		log_cb(lvl, "[Varvara] %s", buf);
	else
		fprintf(stderr, "[Varvara] %s", buf);
}

/* ------------------------------------------------------------------ */
/* Machine state                                                       */

typedef struct {
	Uint8 dat[0x100];
	Uint8 ptr;
} Stack;

static Uint8 *ram;
static Uint8 dev[0x100];
static Stack wst, rst;
static int halted;
static int shutdown_requested;

static char rom_path[4096];
static char rom_dir[4096];
static char save_root[4200];
static char file_root[4200];

static Uint8 emu_dei(Uint8 port);
static void emu_deo(Uint8 port);

/* ------------------------------------------------------------------ */
/* Uxn CPU                                                             */

static inline void push8(Stack *s, Uint8 v) { s->dat[s->ptr++] = v; }
static inline void pushx(Stack *s, Uint16 v, int sh)
{
	if(sh) { push8(s, (Uint8)(v >> 8)); push8(s, (Uint8)v); }
	else push8(s, (Uint8)v);
}
static inline Uint8 pop8(Stack *s, Uint8 *sp) { return s->dat[--(*sp)]; }
static inline Uint16 popx(Stack *s, Uint8 *sp, int sh)
{
	if(sh) {
		Uint8 lo = s->dat[--(*sp)];
		Uint8 hi = s->dat[--(*sp)];
		return (Uint16)((hi << 8) | lo);
	}
	return s->dat[--(*sp)];
}

static Uint16 ram_peek(Uint16 addr, int sh)
{
	return sh ? (Uint16)((ram[addr] << 8) | ram[(Uint16)(addr + 1)]) : ram[addr];
}
static void ram_poke(Uint16 addr, Uint16 v, int sh)
{
	if(sh) { ram[addr] = (Uint8)(v >> 8); ram[(Uint16)(addr + 1)] = (Uint8)v; }
	else ram[addr] = (Uint8)v;
}

static void uxn_eval(Uint16 pc)
{
	unsigned long steps = 0;
	if(!pc || halted || !ram) return;
	for(;;) {
		Uint8 op, k, *sp, kp;
		int sh, r;
		Stack *src, *dst;
		Uint16 a, b, off;

		if(++steps > STEP_LIMIT) {
			core_log(RETRO_LOG_WARN, "vector exceeded step limit, aborted\n");
			return;
		}
		op = ram[pc++];
		/* immediate opcodes */
		switch(op) {
		case 0x00: return; /* BRK */
		case 0x20: /* JCI */
			off = PEEK2(ram + pc); pc += 2;
			if(wst.dat[--wst.ptr]) pc += off;
			continue;
		case 0x40: /* JMI */
			off = PEEK2(ram + pc); pc += 2 + off;
			continue;
		case 0x60: /* JSI */
			off = PEEK2(ram + pc); pc += 2;
			pushx(&rst, pc, 1);
			pc += off;
			continue;
		case 0x80: push8(&wst, ram[pc++]); continue;              /* LIT */
		case 0xa0: push8(&wst, ram[pc]); push8(&wst, ram[(Uint16)(pc + 1)]); pc += 2; continue; /* LIT2 */
		case 0xc0: push8(&rst, ram[pc++]); continue;              /* LITr */
		case 0xe0: push8(&rst, ram[pc]); push8(&rst, ram[(Uint16)(pc + 1)]); pc += 2; continue; /* LIT2r */
		}
		sh = op & 0x20;
		r = op & 0x40;
		k = op & 0x80;
		src = r ? &rst : &wst;
		dst = r ? &wst : &rst;
		kp = src->ptr;
		sp = k ? &kp : &src->ptr;

		switch(op & 0x1f) {
		case 0x01: a = popx(src, sp, sh); pushx(src, a + 1, sh); break; /* INC */
		case 0x02: popx(src, sp, sh); break;                            /* POP */
		case 0x03: b = popx(src, sp, sh); popx(src, sp, sh); pushx(src, b, sh); break; /* NIP */
		case 0x04: b = popx(src, sp, sh); a = popx(src, sp, sh); pushx(src, b, sh); pushx(src, a, sh); break; /* SWP */
		case 0x05: { /* ROT */
			Uint16 c = popx(src, sp, sh);
			b = popx(src, sp, sh);
			a = popx(src, sp, sh);
			pushx(src, b, sh); pushx(src, c, sh); pushx(src, a, sh);
			break;
		}
		case 0x06: a = popx(src, sp, sh); pushx(src, a, sh); pushx(src, a, sh); break; /* DUP */
		case 0x07: b = popx(src, sp, sh); a = popx(src, sp, sh); pushx(src, a, sh); pushx(src, b, sh); pushx(src, a, sh); break; /* OVR */
		case 0x08: b = popx(src, sp, sh); a = popx(src, sp, sh); push8(src, a == b); break; /* EQU */
		case 0x09: b = popx(src, sp, sh); a = popx(src, sp, sh); push8(src, a != b); break; /* NEQ */
		case 0x0a: b = popx(src, sp, sh); a = popx(src, sp, sh); push8(src, a > b); break;  /* GTH */
		case 0x0b: b = popx(src, sp, sh); a = popx(src, sp, sh); push8(src, a < b); break;  /* LTH */
		case 0x0c: /* JMP */
			a = popx(src, sp, sh);
			if(sh) pc = a; else pc += (Sint8)a;
			break;
		case 0x0d: /* JCN */
			a = popx(src, sp, sh);
			b = pop8(src, sp);
			if(b) { if(sh) pc = a; else pc += (Sint8)a; }
			break;
		case 0x0e: /* JSR */
			a = popx(src, sp, sh);
			pushx(dst, pc, 1);
			if(sh) pc = a; else pc += (Sint8)a;
			break;
		case 0x0f: a = popx(src, sp, sh); pushx(dst, a, sh); break; /* STH */
		case 0x10: /* LDZ */
			a = pop8(src, sp);
			if(sh) pushx(src, (Uint16)((ram[a] << 8) | ram[(Uint8)(a + 1)]), 1);
			else push8(src, ram[a]);
			break;
		case 0x11: /* STZ */
			a = pop8(src, sp);
			b = popx(src, sp, sh);
			if(sh) { ram[a] = (Uint8)(b >> 8); ram[(Uint8)(a + 1)] = (Uint8)b; }
			else ram[a] = (Uint8)b;
			break;
		case 0x12: /* LDR */
			a = (Uint16)(pc + (Sint8)pop8(src, sp));
			pushx(src, ram_peek(a, sh), sh);
			break;
		case 0x13: /* STR */
			a = (Uint16)(pc + (Sint8)pop8(src, sp));
			b = popx(src, sp, sh);
			ram_poke(a, b, sh);
			break;
		case 0x14: a = popx(src, sp, 1); pushx(src, ram_peek(a, sh), sh); break; /* LDA */
		case 0x15: a = popx(src, sp, 1); b = popx(src, sp, sh); ram_poke(a, b, sh); break; /* STA */
		case 0x16: /* DEI */
			a = pop8(src, sp);
			if(sh) pushx(src, (Uint16)((emu_dei((Uint8)a) << 8) | emu_dei((Uint8)(a + 1))), 1);
			else push8(src, emu_dei((Uint8)a));
			break;
		case 0x17: /* DEO */
			a = pop8(src, sp);
			b = popx(src, sp, sh);
			if(sh) {
				dev[(Uint8)a] = (Uint8)(b >> 8); emu_deo((Uint8)a);
				dev[(Uint8)(a + 1)] = (Uint8)b; emu_deo((Uint8)(a + 1));
			} else {
				dev[(Uint8)a] = (Uint8)b; emu_deo((Uint8)a);
			}
			if(halted) return;
			break;
		case 0x18: b = popx(src, sp, sh); a = popx(src, sp, sh); pushx(src, a + b, sh); break; /* ADD */
		case 0x19: b = popx(src, sp, sh); a = popx(src, sp, sh); pushx(src, a - b, sh); break; /* SUB */
		case 0x1a: b = popx(src, sp, sh); a = popx(src, sp, sh); pushx(src, (Uint16)(a * b), sh); break; /* MUL */
		case 0x1b: b = popx(src, sp, sh); a = popx(src, sp, sh); pushx(src, b ? a / b : 0, sh); break; /* DIV */
		case 0x1c: b = popx(src, sp, sh); a = popx(src, sp, sh); pushx(src, a & b, sh); break; /* AND */
		case 0x1d: b = popx(src, sp, sh); a = popx(src, sp, sh); pushx(src, a | b, sh); break; /* ORA */
		case 0x1e: b = popx(src, sp, sh); a = popx(src, sp, sh); pushx(src, a ^ b, sh); break; /* EOR */
		case 0x1f: /* SFT */
			b = pop8(src, sp);
			a = popx(src, sp, sh);
			pushx(src, (Uint16)((a >> (b & 0x0f)) << (b >> 4)), sh);
			break;
		}
	}
}

/* ------------------------------------------------------------------ */
/* System device (0x00)                                                */

static Uint32 palette[4];

static void system_palette(void)
{
	int i;
	Uint16 rr = PEEK2(dev + 0x08), gg = PEEK2(dev + 0x0a), bb = PEEK2(dev + 0x0c);
	for(i = 0; i < 4; i++) {
		int sh = 12 - i * 4;
		Uint32 r = ((rr >> sh) & 0xf) * 0x11;
		Uint32 g = ((gg >> sh) & 0xf) * 0x11;
		Uint32 b = ((bb >> sh) & 0xf) * 0x11;
		palette[i] = 0xff000000u | (r << 16) | (g << 8) | b;
	}
}

static void system_expansion(Uint16 addr)
{
	Uint8 *a = ram + addr;
	Uint32 i, len = PEEK2(a + 1);
	if(a[0] == 0x00) { /* fill */
		Uint8 *bank = ram + (PEEK2(a + 3) % RAM_BANKS) * BANK_SIZE;
		Uint16 dst = PEEK2(a + 5);
		Uint8 val = a[7];
		for(i = 0; i < len; i++) bank[(Uint16)(dst + i)] = val;
	} else if(a[0] == 0x01 || a[0] == 0x02) { /* cpyl / cpyr */
		Uint8 *sbank = ram + (PEEK2(a + 3) % RAM_BANKS) * BANK_SIZE;
		Uint16 saddr = PEEK2(a + 5);
		Uint8 *dbank = ram + (PEEK2(a + 7) % RAM_BANKS) * BANK_SIZE;
		Uint16 daddr = PEEK2(a + 9);
		if(a[0] == 0x01)
			for(i = 0; i < len; i++) dbank[(Uint16)(daddr + i)] = sbank[(Uint16)(saddr + i)];
		else
			for(i = len; i > 0; i--) dbank[(Uint16)(daddr + i - 1)] = sbank[(Uint16)(saddr + i - 1)];
	}
}

static void system_debug(void)
{
	char buf[1200];
	int i, n = 0;
	n += snprintf(buf + n, sizeof(buf) - n, "WST");
	for(i = 0; i < wst.ptr && n < 560; i++) n += snprintf(buf + n, sizeof(buf) - n, " %02x", wst.dat[i]);
	n += snprintf(buf + n, sizeof(buf) - n, " | RST");
	for(i = 0; i < rst.ptr && n < 1150; i++) n += snprintf(buf + n, sizeof(buf) - n, " %02x", rst.dat[i]);
	core_log(RETRO_LOG_INFO, "%s\n", buf);
}

static void system_deo(Uint8 p)
{
	switch(p) {
	case 0x03: system_expansion(PEEK2(dev + 0x02)); break;
	case 0x04: wst.ptr = dev[0x04]; break;
	case 0x05: rst.ptr = dev[0x05]; break;
	case 0x08: case 0x09: case 0x0a: case 0x0b: case 0x0c: case 0x0d: system_palette(); break;
	case 0x07: { /* metadata: a version byte followed by text */
		char meta[256];
		Uint16 addr = PEEK2(dev + 0x06);
		int i;
		for(i = 0; i < 255 && ram[(Uint16)(addr + 1 + i)]; i++) {
			char c = (char)ram[(Uint16)(addr + 1 + i)];
			meta[i] = c == '\n' ? ' ' : c;
		}
		meta[i] = 0;
		if(i) core_log(RETRO_LOG_INFO, "ROM: %s\n", meta);
		break;
	}
	case 0x0e: system_debug(); break;
	case 0x0f:
		if(dev[0x0f]) { halted = 1; shutdown_requested = 1; }
		break;
	}
}

/* ------------------------------------------------------------------ */
/* Console device (0x10) — output goes to the RetroArch log            */

static char con_line[2][512];
static int con_len[2];

static void console_deo(Uint8 p)
{
	int which;
	char c;
	if(p != 0x08 && p != 0x09) return;
	which = p - 0x08;
	c = (char)dev[0x10 | p];
	if(c == '\n' || con_len[which] >= 510) {
		con_line[which][con_len[which]] = 0;
		core_log(which ? RETRO_LOG_WARN : RETRO_LOG_INFO, "%s\n", con_line[which]);
		con_len[which] = 0;
		if(c == '\n') return;
	}
	con_line[which][con_len[which]++] = c;
}

/* ------------------------------------------------------------------ */
/* Screen device (0x20)                                                */

static int scr_w, scr_h;
static Uint8 *layer_fg, *layer_bg;
static Uint32 *framebuffer;
static int geometry_changed;

static const Uint8 blending[4][16] = {
	{0, 0, 0, 0, 1, 0, 1, 1, 2, 2, 0, 2, 3, 3, 3, 0},
	{0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3},
	{1, 2, 3, 1, 1, 2, 3, 1, 1, 2, 3, 1, 1, 2, 3, 1},
	{2, 3, 1, 2, 2, 3, 1, 2, 2, 3, 1, 2, 2, 3, 1, 2}};

static void screen_resize(int w, int h)
{
	size_t n;
	if(w < 8) w = 8;
	if(h < 8) h = 8;
	if(w > SCREEN_MAX) w = SCREEN_MAX;
	if(h > SCREEN_MAX) h = SCREEN_MAX;
	n = (size_t)w * (size_t)h;
	free(layer_fg); free(layer_bg); free(framebuffer);
	layer_fg = (Uint8 *)calloc(n, 1);
	layer_bg = (Uint8 *)calloc(n, 1);
	framebuffer = (Uint32 *)calloc(n, sizeof(Uint32));
	scr_w = w;
	scr_h = h;
	POKE2(dev + 0x22, w);
	POKE2(dev + 0x24, h);
	geometry_changed = 1;
}

static inline void put_pixel(Uint8 *layer, Uint16 x, Uint16 y, Uint8 c)
{
	if(x < scr_w && y < scr_h) layer[x + y * scr_w] = c;
}

static void screen_blit(Uint8 *layer, Uint16 addr, Uint16 x, Uint16 y, Uint8 color, int flipx, int flipy, int twobpp)
{
	int v, h;
	int opaque = color % 5;
	for(v = 0; v < 8; v++) {
		Uint8 c0 = ram[(Uint16)(addr + v)];
		Uint8 c1 = twobpp ? ram[(Uint16)(addr + v + 8)] : 0;
		Uint16 py = (Uint16)(y + (flipy ? 7 - v : v));
		for(h = 7; h >= 0; h--, c0 >>= 1, c1 >>= 1) {
			Uint8 ch = (Uint8)((c0 & 1) | ((c1 & 1) << 1));
			if(opaque || ch) {
				Uint16 px = (Uint16)(x + (flipx ? 7 - h : h));
				put_pixel(layer, px, py, blending[ch][color]);
			}
		}
	}
}

static void screen_deo(Uint8 p)
{
	switch(p) {
	case 0x03: screen_resize(PEEK2(dev + 0x22), scr_h); break;
	case 0x05: screen_resize(scr_w, PEEK2(dev + 0x24)); break;
	case 0x0e: { /* pixel */
		Uint8 ctrl = dev[0x2e];
		Uint8 color = ctrl & 0x3;
		Uint8 *layer = (ctrl & 0x40) ? layer_fg : layer_bg;
		Uint16 x = PEEK2(dev + 0x28), y = PEEK2(dev + 0x2a);
		if(ctrl & 0x80) { /* fill */
			int x1 = (ctrl & 0x10) ? 0 : x, x2 = (ctrl & 0x10) ? x : scr_w;
			int y1 = (ctrl & 0x20) ? 0 : y, y2 = (ctrl & 0x20) ? y : scr_h;
			int xx, yy;
			if(x2 > scr_w) x2 = scr_w;
			if(y2 > scr_h) y2 = scr_h;
			for(yy = y1; yy < y2; yy++)
				for(xx = x1; xx < x2; xx++)
					layer[xx + yy * scr_w] = color;
		} else {
			Uint8 move = dev[0x26];
			put_pixel(layer, x, y, color);
			if(move & 0x1) POKE2(dev + 0x28, x + 1);
			if(move & 0x2) POKE2(dev + 0x2a, y + 1);
		}
		break;
	}
	case 0x0f: { /* sprite */
		Uint8 ctrl = dev[0x2f];
		Uint8 move = dev[0x26];
		int i, length = move >> 4;
		int twobpp = !!(ctrl & 0x80);
		Uint8 *layer = (ctrl & 0x40) ? layer_fg : layer_bg;
		Uint8 color = ctrl & 0xf;
		int flipx = !!(ctrl & 0x10), fx = flipx ? -1 : 1;
		int flipy = !!(ctrl & 0x20), fy = flipy ? -1 : 1;
		int dx = (move & 0x1) << 3, dy = (move & 0x2) << 2;
		Uint16 x = PEEK2(dev + 0x28), y = PEEK2(dev + 0x2a), addr = PEEK2(dev + 0x2c);
		Uint16 addr_incr = (Uint16)((move & 0x4) << (1 + twobpp));
		for(i = 0; i <= length; i++) {
			screen_blit(layer, addr,
				(Uint16)(x + dy * fx * i),
				(Uint16)(y + dx * fy * i),
				color, flipx, flipy, twobpp);
			addr += addr_incr;
		}
		if(move & 0x1) POKE2(dev + 0x28, x + dx * fx);
		if(move & 0x2) POKE2(dev + 0x2a, y + dy * fy);
		if(move & 0x4) POKE2(dev + 0x2c, addr);
		break;
	}
	}
}

static void screen_render(void)
{
	size_t i, n = (size_t)scr_w * (size_t)scr_h;
	for(i = 0; i < n; i++) {
		Uint8 f = layer_fg[i];
		framebuffer[i] = palette[f ? f : layer_bg[i]];
	}
}

/* ------------------------------------------------------------------ */
/* Audio devices (0x30-0x60)                                           */
/*
 * Ports per channel: 0 vector, 2 position, 4 output, 8 adsr, a length,
 * c addr, e volume, f pitch. Writing pitch starts a note (pitch 0 releases).
 * Pitch tuning matches the reference: short samples (<=256 bytes) are
 * single-cycle waveforms, longer ones are 44.1kHz recordings of middle C.
 * ADSR: each nibble is a duration in 15ths of a second; attack ramps
 * 0->1, decay 1->0.5, sustain holds 0.5, release 0.5->0.
 */

#define CROSSFADE 200

typedef struct {
	Uint8 samples[0x10000];  /* snapshot of the sample when the note started */
	Uint32 len;
	double pos, inc;
	double vol_l, vol_r;
	Uint32 age;              /* samples since note start */
	Uint32 a, d, s, r;       /* cumulative envelope boundaries in samples */
	Uint32 rel_len;          /* release length for a note-off */
	Uint32 rel_age;
	double rel_from;
	int loop, active, use_env, released;
	int ended;               /* note just finished; fire vector */
	double env;
	float cf[CROSSFADE * 2]; /* tail of the previous note, faded out */
	int cf_pos;
} AudioChannel;

static AudioChannel chan[4];

static double note_freq(int note) { return 440.0 * pow(2.0, (note - 69) / 12.0); }

/* Envelope level for the current sample, or -1 when the note is over */
static double envelope(AudioChannel *c)
{
	Uint32 t = c->age;
	if(c->released) {
		if(c->rel_age >= c->rel_len) return -1.0;
		return c->rel_from * (1.0 - (double)c->rel_age / c->rel_len);
	}
	if(!c->use_env) return 1.0;
	if(t < c->a) return (double)t / c->a;
	if(t < c->d) return 1.0 - 0.5 * (double)(t - c->a) / (c->d - c->a);
	if(t < c->s) return 0.5;
	if(t < c->r) return 0.5 - 0.5 * (double)(t - c->s) / (c->r - c->s);
	return -1.0;
}

/* Produce one stereo frame from a channel and advance it */
static void channel_step(AudioChannel *c, double *l, double *r)
{
	double e, smp;
	Uint32 i0, i1;
	double frac;
	*l = *r = 0;
	if(!c->active) return;
	e = envelope(c);
	if(e < 0) { c->active = 0; c->ended = 1; c->env = 0; return; }
	c->env = e;
	if(c->pos < c->len) {
		i0 = (Uint32)c->pos;
		i1 = i0 + 1;
		if(i1 >= c->len) i1 = c->loop ? 0 : i0;
		frac = c->pos - i0;
		smp = (c->samples[i0] * (1.0 - frac) + c->samples[i1] * frac - 128.0) / 128.0;
		*l = smp * e * c->vol_l;
		*r = smp * e * c->vol_r;
	}
	c->pos += c->inc;
	c->age++;
	if(c->released) c->rel_age++;
	if(c->pos >= c->len) {
		if(c->loop) {
			while(c->pos >= c->len) c->pos -= c->len;
		} else if(!c->use_env && !c->released) {
			/* no envelope: the note ends with the sample */
			c->active = 0; c->ended = 1; c->env = 0;
		}
	}
}

static void audio_start(int ch)
{
	AudioChannel *c = &chan[ch];
	Uint8 *d = dev + 0x30 + ch * 0x10;
	Uint8 pitch = d[0xf];
	int note = pitch & 0x7f, i;
	Uint16 adsr = PEEK2(d + 0x8), addr = PEEK2(d + 0xc);
	Uint32 step = SAMPLE_RATE / 15;

	/* capture the old note's next frames so the switch doesn't click */
	for(i = 0; i < CROSSFADE; i++) {
		double l, r;
		channel_step(c, &l, &r);
		c->cf[i * 2] = (float)l;
		c->cf[i * 2 + 1] = (float)r;
	}
	c->cf_pos = 0;
	c->ended = 0;

	if(pitch == 0) { /* note off: release from the current level */
		if(c->active && !c->released) {
			c->released = 1;
			c->rel_from = c->env;
			c->rel_age = 0;
			c->rel_len = step * (adsr & 0xf);
			if(!c->rel_len) c->rel_len = 1;
		}
		return;
	}
	if(note < 20) note = 20;
	c->len = PEEK2(d + 0xa);
	for(i = 0; i < (int)c->len; i++) c->samples[i] = ram[(Uint16)(addr + i)];
	c->vol_l = (d[0xe] >> 4) / 15.0;
	c->vol_r = (d[0xe] & 0xf) / 15.0;
	c->loop = !(pitch & 0x80);
	if(c->len == 0) { c->active = 0; return; }
	if(c->len <= 256)
		c->inc = c->len * note_freq(note) / SAMPLE_RATE;
	else
		c->inc = note_freq(note) / note_freq(60);
	c->a = step * (adsr >> 12);
	c->d = c->a + step * ((adsr >> 8) & 0xf);
	c->s = c->d + step * ((adsr >> 4) & 0xf);
	c->r = c->s + step * (adsr & 0xf);
	c->use_env = adsr != 0;
	c->pos = 0;
	c->age = 0;
	c->released = 0;
	c->env = c->use_env ? 0.0 : 1.0;
	c->active = 1;
}

static void audio_mix(int16_t *out, int frames)
{
	int i, ch;
	for(i = 0; i < frames; i++) {
		double l = 0, r = 0;
		for(ch = 0; ch < 4; ch++) {
			AudioChannel *c = &chan[ch];
			double cl, cr;
			channel_step(c, &cl, &cr);
			if(c->cf_pos < CROSSFADE) {
				double x = (double)c->cf_pos / CROSSFADE;
				cl = cl * x + c->cf[c->cf_pos * 2] * (1.0 - x);
				cr = cr * x + c->cf[c->cf_pos * 2 + 1] * (1.0 - x);
				c->cf_pos++;
			}
			l += cl;
			r += cr;
		}
		l *= 0.35; r *= 0.35;
		if(l > 1) l = 1;
		if(l < -1) l = -1;
		if(r > 1) r = 1;
		if(r < -1) r = -1;
		out[i * 2] = (int16_t)(l * 32767);
		out[i * 2 + 1] = (int16_t)(r * 32767);
	}
}

static Uint8 audio_dei(int ch, Uint8 p)
{
	AudioChannel *c = &chan[ch];
	Uint8 *d = dev + 0x30 + ch * 0x10;
	switch(p) {
	case 0x2: return (Uint8)((Uint16)c->pos >> 8);
	case 0x3: return (Uint8)((Uint16)c->pos);
	case 0x4: return c->active ? (Uint8)(c->env * 255) : 0;
	}
	return d[p];
}

static void audio_deo(int ch, Uint8 p)
{
	if(p == 0xf) audio_start(ch);
}

/* ------------------------------------------------------------------ */
/* Controller (0x80) and Mouse (0x90)                                  */

static void controller_key(Uint8 c)
{
	/* ROMs without a controller vector but with a console vector are
	 * command-line style programs: feed typed keys to them as stdin */
	if(!PEEK2(dev + 0x80) && PEEK2(dev + 0x10)) {
		dev[0x12] = c;
		dev[0x17] = 1;
		uxn_eval(PEEK2(dev + 0x10));
		dev[0x17] = 0;
		return;
	}
	dev[0x83] = c;
	uxn_eval(PEEK2(dev + 0x80));
	dev[0x83] = 0;
}

/* keyboard events can arrive on another thread: queue them */
#define KEYQ 256
static volatile Uint8 keyq[KEYQ];
static volatile unsigned keyq_w, keyq_r;
static volatile Uint8 kb_mods; /* 0x01 ctrl 0x02 alt 0x04 shift 0x08 home */
static volatile Uint8 kb_arrows; /* 0x10 up 0x20 down 0x40 left 0x80 right */

static void queue_key(Uint8 ch)
{
	if(ch && ((keyq_w + 1) % KEYQ) != keyq_r) {
		keyq[keyq_w] = ch;
		keyq_w = (keyq_w + 1) % KEYQ;
	}
}

static void keyboard_cb(bool down, unsigned keycode, uint32_t character, uint16_t mods)
{
	Uint8 bit = 0, ch = 0;
	(void)mods;
	switch(keycode) {
	case RETROK_LCTRL: case RETROK_RCTRL: bit = 0x01; break;
	case RETROK_LALT: case RETROK_RALT: bit = 0x02; break;
	case RETROK_LSHIFT: case RETROK_RSHIFT: bit = 0x04; break;
	case RETROK_HOME: bit = 0x08; break;
	case RETROK_UP: kb_arrows = down ? (kb_arrows | 0x10) : (kb_arrows & ~0x10); return;
	case RETROK_DOWN: kb_arrows = down ? (kb_arrows | 0x20) : (kb_arrows & ~0x20); return;
	case RETROK_LEFT: kb_arrows = down ? (kb_arrows | 0x40) : (kb_arrows & ~0x40); return;
	case RETROK_RIGHT: kb_arrows = down ? (kb_arrows | 0x80) : (kb_arrows & ~0x80); return;
	case RETROK_BACKSPACE: ch = 0x08; break;
	case RETROK_TAB: ch = 0x09; break;
	case RETROK_RETURN: ch = 0x0d; break;
	case RETROK_ESCAPE: ch = 0x1b; break;
	case RETROK_DELETE: ch = 0x7f; break;
	default: break;
	}
	if(bit) {
		kb_mods = down ? (kb_mods | bit) : (kb_mods & ~bit);
		return;
	}
	if(!down) return;
	if(!ch && character > 0 && character < 0x80) ch = (Uint8)character;
	queue_key(ch);
}

/* ---------------- On-screen keyboard ---------------- */

#include "osk_font.h"

enum { OSK_CHAR, OSK_SHIFT, OSK_CAPS, OSK_DONE };
typedef struct { const char *label; const char *shift_label; Uint8 ch, sch; int w, kind; } OskKey;

#define K(c, s) {NULL, NULL, c, s, 1, OSK_CHAR}
static const OskKey osk_row0[] = {K('`','~'),K('1','!'),K('2','@'),K('3','#'),K('4','$'),K('5','%'),K('6','^'),K('7','&'),K('8','*'),K('9','('),K('0',')'),K('-','_'),K('=','+')};
static const OskKey osk_row1[] = {K('q','Q'),K('w','W'),K('e','E'),K('r','R'),K('t','T'),K('y','Y'),K('u','U'),K('i','I'),K('o','O'),K('p','P'),K('[','{'),K(']','}'),K('\\','|')};
static const OskKey osk_row2[] = {K('a','A'),K('s','S'),K('d','D'),K('f','F'),K('g','G'),K('h','H'),K('j','J'),K('k','K'),K('l','L'),K(';',':'),K('\'','"'),{"Enter","Enter",0x0d,0x0d,2,OSK_CHAR}};
static const OskKey osk_row3[] = {{"Shift","SHIFT",0,0,3,OSK_SHIFT},K('z','Z'),K('x','X'),K('c','C'),K('v','V'),K('b','B'),K('n','N'),K('m','M'),K(',','<'),K('.','>'),K('/','?')};
static const OskKey osk_row4[] = {{"Esc","Esc",0x1b,0x1b,2,OSK_CHAR},{"Tab","Tab",0x09,0x09,2,OSK_CHAR},{"Space","Space",' ',' ',3,OSK_CHAR},{"Del","Del",0x08,0x08,2,OSK_CHAR},{"Caps","CAPS",0,0,2,OSK_CAPS},{"Done","Done",0,0,2,OSK_DONE}};
#undef K
static const OskKey *osk_rows[5] = {osk_row0, osk_row1, osk_row2, osk_row3, osk_row4};
static const int osk_row_len[5] = {13, 13, 12, 11, 6};
#define OSK_COLS 13
#define OSK_ROWS 5

static int osk_open, osk_row, osk_col, osk_shift, osk_caps;
static int osk_toggle_id = 14; /* RETRO_DEVICE_ID_JOYPAD_L3 */
static Uint32 osk_prev_pad;
static int osk_repeat_dir, osk_repeat_timer;
static int osk_touch_held;

static void osk_geometry(int *x0, int *y0, int *kw, int *kh)
{
	*kw = scr_w / OSK_COLS;
	*kh = 20;
	if(*kh * OSK_ROWS > scr_h * 3 / 5) *kh = scr_h * 3 / 5 / OSK_ROWS;
	if(*kh < 4) *kh = 4;
	if(*kw < 2) *kw = 2;
	*x0 = (scr_w - *kw * OSK_COLS) / 2;
	*y0 = scr_h - *kh * OSK_ROWS;
}

/* key index at a grid column (keys can be wider than one column) */
static int osk_key_at(int row, int col)
{
	int i, x = 0;
	for(i = 0; i < osk_row_len[row]; i++) {
		x += osk_rows[row][i].w;
		if(col < x) return i;
	}
	return osk_row_len[row] - 1;
}

static int osk_key_col(int row, int key)
{
	int i, x = 0;
	for(i = 0; i < key; i++) x += osk_rows[row][i].w;
	return x;
}

static void osk_press(int row, int key)
{
	const OskKey *k = &osk_rows[row][key];
	int upper;
	switch(k->kind) {
	case OSK_SHIFT: osk_shift = !osk_shift; return;
	case OSK_CAPS: osk_caps = !osk_caps; return;
	case OSK_DONE: osk_open = 0; return;
	}
	upper = osk_shift;
	if(k->ch >= 'a' && k->ch <= 'z') upper ^= osk_caps;
	queue_key(upper ? k->sch : k->ch);
	osk_shift = 0;
}

static void osk_move(int dir)
{
	int col = osk_key_col(osk_row, osk_col);
	switch(dir) {
	case 0: osk_row = (osk_row + OSK_ROWS - 1) % OSK_ROWS; osk_col = osk_key_at(osk_row, col); break;
	case 1: osk_row = (osk_row + 1) % OSK_ROWS; osk_col = osk_key_at(osk_row, col); break;
	case 2: osk_col = (osk_col + osk_row_len[osk_row] - 1) % osk_row_len[osk_row]; break;
	case 3: osk_col = (osk_col + 1) % osk_row_len[osk_row]; break;
	}
}

/* Gamepad control while the keyboard is open */
static void osk_pad(Uint32 pad)
{
	Uint32 pressed = pad & ~osk_prev_pad;
	int dir = -1;
	osk_prev_pad = pad;
	if(pressed & (1u << RETRO_DEVICE_ID_JOYPAD_A)) osk_press(osk_row, osk_col);
	if(pressed & (1u << RETRO_DEVICE_ID_JOYPAD_B)) queue_key(0x08);
	if(pressed & (1u << RETRO_DEVICE_ID_JOYPAD_Y)) osk_shift = !osk_shift;
	if(pressed & (1u << RETRO_DEVICE_ID_JOYPAD_X)) queue_key(' ');
	if(pressed & (1u << RETRO_DEVICE_ID_JOYPAD_START)) queue_key(0x0d);
	/* d-pad with auto-repeat */
	if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_UP)) dir = 0;
	else if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_DOWN)) dir = 1;
	else if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_LEFT)) dir = 2;
	else if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_RIGHT)) dir = 3;
	if(dir < 0) { osk_repeat_dir = -1; return; }
	if(dir != osk_repeat_dir) {
		osk_repeat_dir = dir;
		osk_repeat_timer = 18;
		osk_move(dir);
	} else if(--osk_repeat_timer <= 0) {
		osk_repeat_timer = 4;
		osk_move(dir);
	}
}

/* Touch on the keyboard; returns 1 if the touch was used by it */
static int osk_touch(int px, int py, int down)
{
	int x0, y0, kw, kh, row, col, key;
	osk_geometry(&x0, &y0, &kw, &kh);
	if(!down) { osk_touch_held = 0; return 0; }
	if(py < y0 || px < x0 || px >= x0 + kw * OSK_COLS) return osk_touch_held;
	if(!osk_touch_held) {
		row = (py - y0) / kh;
		col = (px - x0) / kw;
		if(row >= OSK_ROWS) row = OSK_ROWS - 1;
		key = osk_key_at(row, col);
		osk_row = row;
		osk_col = key;
		osk_press(row, key);
		osk_touch_held = 1;
	}
	return 1;
}

static void osk_fill(int x, int y, int w, int h, Uint32 color)
{
	int i, j;
	for(j = y; j < y + h; j++) {
		if(j < 0 || j >= scr_h) continue;
		for(i = x; i < x + w; i++)
			if(i >= 0 && i < scr_w) framebuffer[i + j * scr_w] = color;
	}
}

static void osk_text(const char *s, int cx, int cy, Uint32 color)
{
	int len = (int)strlen(s), x = cx - len * 4, y = cy - 8, i, gx, gy;
	for(i = 0; i < len; i++) {
		unsigned char c = (unsigned char)s[i];
		const unsigned char *g;
		if(c < 32 || c > 126) continue;
		g = osk_font[c - 32];
		for(gy = 0; gy < 16; gy++)
			for(gx = 0; gx < 8; gx++)
				if(g[gy] & (0x80 >> gx)) {
					int px = x + i * 8 + gx, py = y + gy;
					if(px >= 0 && px < scr_w && py >= 0 && py < scr_h)
						framebuffer[px + py * scr_w] = color;
				}
	}
}

static void osk_draw(void)
{
	int x0, y0, kw, kh, row, i, j;
	osk_geometry(&x0, &y0, &kw, &kh);
	/* solid backing behind the keyboard */
	for(j = y0 < 0 ? 0 : y0; j < scr_h; j++)
		for(i = 0; i < scr_w; i++)
			framebuffer[i + j * scr_w] = 0xff1a1a1au;
	for(row = 0; row < OSK_ROWS; row++) {
		int col = 0;
		for(i = 0; i < osk_row_len[row]; i++) {
			const OskKey *k = &osk_rows[row][i];
			int x = x0 + col * kw, y = y0 + row * kh, w = k->w * kw;
			int sel = row == osk_row && i == osk_col;
			int lit = (k->kind == OSK_SHIFT && osk_shift) || (k->kind == OSK_CAPS && osk_caps);
			Uint32 bg = sel ? 0xffffffffu : lit ? 0xff4a6fa5u : 0xff3a3a3au;
			Uint32 fg = sel ? 0xff000000u : 0xffffffffu;
			char buf[16];
			const char *label;
			osk_fill(x + 1, y + 1, w - 2, kh - 2, bg);
			if(k->label) {
				label = osk_shift ? k->shift_label : k->label;
				/* shorten long labels on narrow keys */
				if((int)strlen(label) * 8 > w - 2) {
					int fit = (w - 2) / 8;
					if(fit < 1) fit = 1;
					if(fit > 15) fit = 15;
					memcpy(buf, label, fit);
					buf[fit] = 0;
					label = buf;
				}
			} else {
				int upper = osk_shift;
				if(k->ch >= 'a' && k->ch <= 'z') upper ^= osk_caps;
				buf[0] = (char)(upper ? k->sch : k->ch);
				buf[1] = 0;
				label = buf;
			}
			if(kh >= 12 && kw >= 8) osk_text(label, x + w / 2, y + kh / 2, fg);
			col += k->w;
		}
	}
}

/* ---------------- Gamepad, mouse ---------------- */

static Uint8 last_buttons[4];
static double cursor_x, cursor_y;
static int cursor_speed = 4;
static int multiplayer;
static int16_t last_ptr_x, last_ptr_y;
static Uint8 last_mouse_state;
static int toggle_prev;

static void mouse_update(int nx, int ny, Uint8 state, int sx, int sy)
{
	Uint16 ox = PEEK2(dev + 0x92), oy = PEEK2(dev + 0x94);
	if(nx < 0) nx = 0;
	if(ny < 0) ny = 0;
	if(nx >= scr_w) nx = scr_w - 1;
	if(ny >= scr_h) ny = scr_h - 1;
	if(nx == ox && ny == oy && state == last_mouse_state && !sx && !sy) return;
	POKE2(dev + 0x92, nx);
	POKE2(dev + 0x94, ny);
	dev[0x96] = state;
	POKE2(dev + 0x9a, (Uint16)sx);
	POKE2(dev + 0x9c, (Uint16)sy);
	last_mouse_state = state;
	uxn_eval(PEEK2(dev + 0x90));
	POKE2(dev + 0x9a, 0);
	POKE2(dev + 0x9c, 0);
}

static Uint32 read_pad(unsigned port)
{
	Uint32 bits = 0;
	unsigned id;
	for(id = 0; id < 16; id++)
		if(input_state_cb(port, RETRO_DEVICE_JOYPAD, 0, id)) bits |= 1u << id;
	return bits;
}

static Uint8 pad_to_varvara(Uint32 pad)
{
	Uint8 b = 0;
	if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_A)) b |= 0x01;
	if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_B)) b |= 0x02;
	if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_SELECT)) b |= 0x04;
	if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_START)) b |= 0x08;
	if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_UP)) b |= 0x10;
	if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_DOWN)) b |= 0x20;
	if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_LEFT)) b |= 0x40;
	if(pad & (1u << RETRO_DEVICE_ID_JOYPAD_RIGHT)) b |= 0x80;
	return b;
}

static int toggle_down(Uint32 pad)
{
	if(osk_toggle_id < 0) return 0;
	if(osk_toggle_id == 100) /* Select + Start */
		return (pad & (1u << RETRO_DEVICE_ID_JOYPAD_SELECT)) && (pad & (1u << RETRO_DEVICE_ID_JOYPAD_START));
	return !!(pad & (1u << osk_toggle_id));
}

static void process_input(void)
{
	Uint8 state = 0;
	int16_t px, py, ax, ay;
	int sx = 0, sy = 0, p, ptr_down, tdown, used_by_osk = 0;
	Uint32 pad0;

	input_poll_cb();
	pad0 = read_pad(0);

	/* on-screen keyboard toggle (edge triggered) */
	tdown = toggle_down(pad0);
	if(tdown && !toggle_prev) {
		osk_open = !osk_open;
		osk_shift = 0;
		osk_prev_pad = pad0; /* don't treat held buttons as new presses */
	}
	toggle_prev = tdown;

	/* Player 1 (+ keyboard modifiers) and optionally players 2-4.
	 * Events carry the player id in port 0x84; afterwards the ports are
	 * restored to player 1 so single-player ROMs keep working. */
	for(p = 0; p < (multiplayer ? 4 : 1); p++) {
		Uint32 pad = p ? read_pad(p) : pad0;
		Uint8 b;
		if(p == 0 && osk_open) {
			if(!tdown) osk_pad(pad);
			pad = 0;
		}
		b = pad_to_varvara(pad);
		if(p == 0) b |= kb_mods | kb_arrows;
		if(b != last_buttons[p]) {
			last_buttons[p] = b;
			dev[0x84] = (Uint8)p;
			dev[0x82] = b;
			uxn_eval(PEEK2(dev + 0x80));
			dev[0x84] = 0;
			dev[0x82] = last_buttons[0];
		}
	}
	while(keyq_r != keyq_w) {
		Uint8 c = keyq[keyq_r];
		keyq_r = (keyq_r + 1) % KEYQ;
		controller_key(c);
	}

	/* Mouse: touchscreen/pointer, real mouse, or right stick + R1/L1 */
	px = input_state_cb(0, RETRO_DEVICE_POINTER, 0, RETRO_DEVICE_ID_POINTER_X);
	py = input_state_cb(0, RETRO_DEVICE_POINTER, 0, RETRO_DEVICE_ID_POINTER_Y);
	ptr_down = input_state_cb(0, RETRO_DEVICE_POINTER, 0, RETRO_DEVICE_ID_POINTER_PRESSED) != 0;
	if(osk_open) {
		int tx = (int)((px + 0x7fff) * (double)scr_w / 0xfffe);
		int ty = (int)((py + 0x7fff) * (double)scr_h / 0xfffe);
		used_by_osk = osk_touch(tx, ty, ptr_down);
	} else {
		osk_touch_held = 0;
	}
	if(!used_by_osk && (ptr_down || ((px != last_ptr_x || py != last_ptr_y) && (px || py)))) {
		cursor_x = (px + 0x7fff) * (double)scr_w / 0xfffe;
		cursor_y = (py + 0x7fff) * (double)scr_h / 0xfffe;
	}
	last_ptr_x = px;
	last_ptr_y = py;

	ax = input_state_cb(0, RETRO_DEVICE_ANALOG, RETRO_DEVICE_INDEX_ANALOG_RIGHT, RETRO_DEVICE_ID_ANALOG_X);
	ay = input_state_cb(0, RETRO_DEVICE_ANALOG, RETRO_DEVICE_INDEX_ANALOG_RIGHT, RETRO_DEVICE_ID_ANALOG_Y);
	if(ax > 6000 || ax < -6000) cursor_x += ax / 32768.0 * cursor_speed;
	if(ay > 6000 || ay < -6000) cursor_y += ay / 32768.0 * cursor_speed;
	if(cursor_x < 0) cursor_x = 0;
	if(cursor_y < 0) cursor_y = 0;
	if(cursor_x > scr_w - 1) cursor_x = scr_w - 1;
	if(cursor_y > scr_h - 1) cursor_y = scr_h - 1;

	if(ptr_down && !used_by_osk) state |= 0x01;
	if(input_state_cb(0, RETRO_DEVICE_MOUSE, 0, RETRO_DEVICE_ID_MOUSE_LEFT)) state |= 0x01;
	if(input_state_cb(0, RETRO_DEVICE_MOUSE, 0, RETRO_DEVICE_ID_MOUSE_MIDDLE)) state |= 0x02;
	if(input_state_cb(0, RETRO_DEVICE_MOUSE, 0, RETRO_DEVICE_ID_MOUSE_RIGHT)) state |= 0x04;
	if(pad0 & (1u << RETRO_DEVICE_ID_JOYPAD_R)) state |= 0x01;
	if(pad0 & (1u << RETRO_DEVICE_ID_JOYPAD_L)) state |= 0x04;
	if(input_state_cb(0, RETRO_DEVICE_MOUSE, 0, RETRO_DEVICE_ID_MOUSE_WHEELUP)) sy = -1;
	if(input_state_cb(0, RETRO_DEVICE_MOUSE, 0, RETRO_DEVICE_ID_MOUSE_WHEELDOWN)) sy = 1;

	mouse_update((int)cursor_x, (int)cursor_y, state, sx, sy);
}

/* ------------------------------------------------------------------ */
/* File devices (0xa0, 0xb0)                                           */

typedef struct {
	FILE *f;
	int mode; /* 0 idle, 1 read, 2 write */
	char path[5200];
	int valid;
	char *dirbuf;
	size_t dirlen, dirpos;
} UxnFile;

static UxnFile files[2];

static void file_reset(UxnFile *uf)
{
	if(uf->f) fclose(uf->f);
	uf->f = NULL;
	uf->mode = 0;
	free(uf->dirbuf);
	uf->dirbuf = NULL;
	uf->dirlen = uf->dirpos = 0;
}

static int is_dir(const char *p)
{
	struct stat st;
	return stat(p, &st) == 0 && S_ISDIR(st.st_mode);
}

static void file_set_name(UxnFile *uf, Uint16 addr)
{
	char name[1024];
	int i;
	file_reset(uf);
	for(i = 0; i < 1023 && ram[(Uint16)(addr + i)]; i++) name[i] = (char)ram[(Uint16)(addr + i)];
	name[i] = 0;
	uf->valid = 0;
	if(strstr(name, "..") || name[0] == '/' || name[0] == '\\' || (name[0] && name[1] == ':')) return; /* sandbox */
	if(name[0] == '.' && (name[1] == 0 || (name[1] == '/' && name[2] == 0)))
		snprintf(uf->path, sizeof(uf->path), "%s", file_root);
	else
		snprintf(uf->path, sizeof(uf->path), "%s/%.900s", file_root, name);
	uf->valid = 1;
}

static void stat_string(const char *path, char out[4])
{
	struct stat st;
	if(stat(path, &st) != 0) memcpy(out, "!!!!", 4);
	else if(S_ISDIR(st.st_mode)) memcpy(out, "----", 4);
	else if(st.st_size > 0xffff) memcpy(out, "????", 4);
	else {
		static const char hx[] = "0123456789abcdef";
		unsigned s = (unsigned)st.st_size;
		out[0] = hx[(s >> 12) & 0xf]; out[1] = hx[(s >> 8) & 0xf];
		out[2] = hx[(s >> 4) & 0xf]; out[3] = hx[s & 0xf];
	}
}

static void build_dirlist(UxnFile *uf)
{
	DIR *d = opendir(uf->path);
	struct dirent *e;
	size_t cap = 4096;
	uf->dirbuf = (char *)malloc(cap);
	uf->dirlen = uf->dirpos = 0;
	if(!d) return;
	while((e = readdir(d))) {
		char full[5600], st[4], line[1100];
		int n;
		if(e->d_name[0] == '.') continue;
		snprintf(full, sizeof(full), "%s/%s", uf->path, e->d_name);
		stat_string(full, st);
		n = snprintf(line, sizeof(line), "%.4s %s%s\n", st, e->d_name, is_dir(full) ? "/" : "");
		if(n <= 0 || n >= (int)sizeof(line)) continue;
		if(uf->dirlen + n + 1 > cap) {
			cap = (cap + n) * 2;
			uf->dirbuf = (char *)realloc(uf->dirbuf, cap);
		}
		memcpy(uf->dirbuf + uf->dirlen, line, n);
		uf->dirlen += n;
	}
	closedir(d);
}

static Uint16 file_read(UxnFile *uf, Uint16 addr, Uint16 len)
{
	Uint32 maxlen = 0x10000 - addr;
	if(len > maxlen) len = (Uint16)maxlen;
	if(!uf->valid) return 0;
	if(is_dir(uf->path)) {
		size_t n = 0;
		if(!uf->dirbuf) build_dirlist(uf);
		/* only hand out whole lines */
		while(uf->dirpos + n < uf->dirlen) {
			char *nl = memchr(uf->dirbuf + uf->dirpos + n, '\n', uf->dirlen - uf->dirpos - n);
			size_t linelen = nl ? (size_t)(nl - (uf->dirbuf + uf->dirpos + n)) + 1 : uf->dirlen - uf->dirpos - n;
			if(n + linelen > len) break;
			n += linelen;
		}
		memcpy(ram + addr, uf->dirbuf + uf->dirpos, n);
		uf->dirpos += n;
		return (Uint16)n;
	}
	if(uf->mode != 1) {
		file_reset(uf);
		uf->f = fopen(uf->path, "rb");
		if(!uf->f) return 0;
		uf->mode = 1;
	}
	return (Uint16)fread(ram + addr, 1, len, uf->f);
}

static Uint16 file_write(UxnFile *uf, Uint16 addr, Uint16 len, int append)
{
	Uint32 maxlen = 0x10000 - addr;
	if(len > maxlen) len = (Uint16)maxlen;
	if(!uf->valid) return 0;
	if(uf->mode != 2) {
		file_reset(uf);
		uf->f = fopen(uf->path, append ? "ab" : "wb");
		if(!uf->f) return 0;
		uf->mode = 2;
	}
	len = (Uint16)fwrite(ram + addr, 1, len, uf->f);
	fflush(uf->f);
	return len;
}

static void file_deo(int id, Uint8 p)
{
	UxnFile *uf = &files[id];
	Uint8 *d = dev + 0xa0 + id * 0x10;
	Uint16 res = 0;
	switch(p) {
	case 0x5: { /* stat */
		Uint16 addr = PEEK2(d + 0x4), len = PEEK2(d + 0xa);
		char st[4];
		int i;
		if(!uf->valid) break;
		stat_string(uf->path, st);
		for(i = 0; i < 4 && i < len; i++) ram[(Uint16)(addr + i)] = (Uint8)st[i];
		res = (Uint16)i;
		POKE2(d + 0x2, res);
		break;
	}
	case 0x6: /* delete */
		if(uf->valid) {
			file_reset(uf);
			res = remove(uf->path) == 0;
		}
		POKE2(d + 0x2, res);
		break;
	case 0x9: /* name */
		file_set_name(uf, PEEK2(d + 0x8));
		POKE2(d + 0x2, 0);
		break;
	case 0xd: /* read */
		res = file_read(uf, PEEK2(d + 0xc), PEEK2(d + 0xa));
		POKE2(d + 0x2, res);
		break;
	case 0xf: /* write */
		res = file_write(uf, PEEK2(d + 0xe), PEEK2(d + 0xa), d[0x7]);
		POKE2(d + 0x2, res);
		break;
	}
}

/* ------------------------------------------------------------------ */
/* Datetime (0xc0)                                                     */

static Uint8 datetime_dei(Uint8 p)
{
	time_t seconds = time(NULL);
	struct tm zt, *t = localtime(&seconds);
	if(!t) { memset(&zt, 0, sizeof(zt)); t = &zt; }
	switch(p) {
	case 0x0: return (Uint8)((t->tm_year + 1900) >> 8);
	case 0x1: return (Uint8)(t->tm_year + 1900);
	case 0x2: return (Uint8)t->tm_mon;
	case 0x3: return (Uint8)t->tm_mday;
	case 0x4: return (Uint8)t->tm_hour;
	case 0x5: return (Uint8)t->tm_min;
	case 0x6: return (Uint8)t->tm_sec;
	case 0x7: return (Uint8)t->tm_wday;
	case 0x8: return (Uint8)(t->tm_yday >> 8);
	case 0x9: return (Uint8)t->tm_yday;
	case 0xa: return (Uint8)(t->tm_isdst > 0);
	}
	return dev[0xc0 | p];
}

/* ------------------------------------------------------------------ */
/* Device dispatch                                                     */

static Uint8 emu_dei(Uint8 port)
{
	Uint8 d = port & 0xf0, p = port & 0x0f;
	switch(d) {
	case 0x00:
		if(p == 0x04) return wst.ptr;
		if(p == 0x05) return rst.ptr;
		break;
	case 0x30: case 0x40: case 0x50: case 0x60:
		return audio_dei((d >> 4) - 3, p);
	case 0xc0:
		return datetime_dei(p);
	}
	return dev[port];
}

static void emu_deo(Uint8 port)
{
	Uint8 d = port & 0xf0, p = port & 0x0f;
	switch(d) {
	case 0x00: system_deo(p); break;
	case 0x10: console_deo(p); break;
	case 0x20: screen_deo(p); break;
	case 0x30: case 0x40: case 0x50: case 0x60: audio_deo((d >> 4) - 3, p); break;
	case 0xa0: file_deo(0, p); break;
	case 0xb0: file_deo(1, p); break;
	}
}

/* ------------------------------------------------------------------ */
/* Core options                                                        */

static void check_variables(void)
{
	struct retro_variable var;
	var.key = "varvara_cursor_speed";
	var.value = NULL;
	if(environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &var) && var.value)
		cursor_speed = atoi(var.value);
	if(cursor_speed <= 0) cursor_speed = 4;

	var.key = "varvara_osk_button";
	var.value = NULL;
	if(environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &var) && var.value) {
		if(!strcmp(var.value, "R3")) osk_toggle_id = 15;
		else if(!strcmp(var.value, "L2")) osk_toggle_id = 12;
		else if(!strcmp(var.value, "R2")) osk_toggle_id = 13;
		else if(!strcmp(var.value, "Select+Start")) osk_toggle_id = 100;
		else if(!strcmp(var.value, "Disabled")) osk_toggle_id = -1;
		else osk_toggle_id = 14;
	}

	var.key = "varvara_multiplayer";
	var.value = NULL;
	multiplayer = environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &var) && var.value && !strcmp(var.value, "enabled");

	var.key = "varvara_file_root";
	var.value = NULL;
	if(environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &var) && var.value && !strcmp(var.value, "Save folder"))
		snprintf(file_root, sizeof(file_root), "%s", save_root);
	else
		snprintf(file_root, sizeof(file_root), "%s", rom_dir[0] ? rom_dir : ".");
}

/* ------------------------------------------------------------------ */
/* libretro API                                                        */

RETRO_API unsigned retro_api_version(void) { return RETRO_API_VERSION; }

RETRO_API void retro_set_environment(retro_environment_t cb)
{
	static const struct retro_variable vars[] = {
		{"varvara_file_root", "File device folder; ROM folder|Save folder"},
		{"varvara_cursor_speed", "Right-stick cursor speed; 4|2|6|8|12|16"},
		{"varvara_osk_button", "On-screen keyboard button; L3|R3|L2|R2|Select+Start|Disabled"},
		{"varvara_multiplayer", "Controllers 2-4 (player port); disabled|enabled"},
		{NULL, NULL}};
	struct retro_log_callback logging;
	environ_cb = cb;
	if(cb(RETRO_ENVIRONMENT_GET_LOG_INTERFACE, &logging)) log_cb = logging.log;
	cb(RETRO_ENVIRONMENT_SET_VARIABLES, (void *)vars);
}

RETRO_API void retro_set_video_refresh(retro_video_refresh_t cb) { video_cb = cb; }
RETRO_API void retro_set_audio_sample(retro_audio_sample_t cb) { (void)cb; }
RETRO_API void retro_set_audio_sample_batch(retro_audio_sample_batch_t cb) { audio_batch_cb = cb; }
RETRO_API void retro_set_input_poll(retro_input_poll_t cb) { input_poll_cb = cb; }
RETRO_API void retro_set_input_state(retro_input_state_t cb) { input_state_cb = cb; }
RETRO_API void retro_set_controller_port_device(unsigned port, unsigned device) { (void)port; (void)device; }

RETRO_API void retro_init(void) {}

RETRO_API void retro_deinit(void) {}

RETRO_API void retro_get_system_info(struct retro_system_info *info)
{
	memset(info, 0, sizeof(*info));
	info->library_name = "Varvara (Uxn)";
	info->library_version = "1.1.0";
	info->valid_extensions = "rom|uxn";
	info->need_fullpath = true;
	info->block_extract = false;
}

RETRO_API void retro_get_system_av_info(struct retro_system_av_info *info)
{
	memset(info, 0, sizeof(*info));
	info->geometry.base_width = scr_w ? scr_w : 512;
	info->geometry.base_height = scr_h ? scr_h : 320;
	info->geometry.max_width = SCREEN_MAX;
	info->geometry.max_height = SCREEN_MAX;
	info->geometry.aspect_ratio = 0.0f;
	info->timing.fps = FPS;
	info->timing.sample_rate = SAMPLE_RATE;
	geometry_changed = 0;
}

static void machine_free(void)
{
	free(ram); ram = NULL;
	free(layer_fg); layer_fg = NULL;
	free(layer_bg); layer_bg = NULL;
	free(framebuffer); framebuffer = NULL;
	file_reset(&files[0]);
	file_reset(&files[1]);
}

static int machine_boot(void)
{
	FILE *f;
	size_t n;
	machine_free();
	memset(dev, 0, sizeof(dev));
	memset(&wst, 0, sizeof(wst));
	memset(&rst, 0, sizeof(rst));
	memset(chan, 0, sizeof(chan));
	memset(files, 0, sizeof(files));
	memset(palette, 0, sizeof(palette));
	halted = shutdown_requested = 0;
	memset(last_buttons, 0, sizeof(last_buttons));
	last_mouse_state = 0;
	osk_open = osk_shift = osk_caps = 0;
	osk_row = osk_col = 0;
	keyq_r = keyq_w = 0;
	con_len[0] = con_len[1] = 0;

	ram = (Uint8 *)calloc(RAM_BANKS, BANK_SIZE);
	if(!ram) return 0;
	f = fopen(rom_path, "rb");
	if(!f) {
		core_log(RETRO_LOG_ERROR, "cannot open %s\n", rom_path);
		return 0;
	}
	n = fread(ram + 0x100, 1, RAM_BANKS * BANK_SIZE - 0x100, f);
	fclose(f);
	core_log(RETRO_LOG_INFO, "loaded %s (%u bytes)\n", rom_path, (unsigned)n);
	screen_resize(512, 320);
	cursor_x = scr_w / 2;
	cursor_y = scr_h / 2;
	uxn_eval(0x0100);
	return 1;
}

RETRO_API bool retro_load_game(const struct retro_game_info *game)
{
	enum retro_pixel_format fmt = RETRO_PIXEL_FORMAT_XRGB8888;
	struct retro_keyboard_callback kcb;
	const char *sysdir = NULL, *savedir = NULL;
	char *slash;
	static struct retro_input_descriptor desc[] = {
		{0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_A, "A (Ctrl)"},
		{0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_B, "B (Alt)"},
		{0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_SELECT, "Select (Shift)"},
		{0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_START, "Start (Home)"},
		{0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_UP, "Up"},
		{0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_DOWN, "Down"},
		{0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_LEFT, "Left"},
		{0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_RIGHT, "Right"},
		{0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_R, "Mouse left click"},
		{0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_L, "Mouse right click"},
		{0, RETRO_DEVICE_JOYPAD, 0, 14, "On-screen keyboard (L3, see options)"},
		{0, RETRO_DEVICE_ANALOG, RETRO_DEVICE_INDEX_ANALOG_RIGHT, RETRO_DEVICE_ID_ANALOG_X, "Mouse X"},
		{0, RETRO_DEVICE_ANALOG, RETRO_DEVICE_INDEX_ANALOG_RIGHT, RETRO_DEVICE_ID_ANALOG_Y, "Mouse Y"},
		{0, 0, 0, 0, NULL}};

	if(!game || !game->path) return false;
	if(!environ_cb(RETRO_ENVIRONMENT_SET_PIXEL_FORMAT, &fmt)) {
		core_log(RETRO_LOG_ERROR, "XRGB8888 not supported\n");
		return false;
	}
	environ_cb(RETRO_ENVIRONMENT_SET_INPUT_DESCRIPTORS, desc);
	kcb.callback = keyboard_cb;
	environ_cb(RETRO_ENVIRONMENT_SET_KEYBOARD_CALLBACK, &kcb);

	snprintf(rom_path, sizeof(rom_path), "%s", game->path);
	snprintf(rom_dir, sizeof(rom_dir), "%s", game->path);
	slash = strrchr(rom_dir, '/');
	if(!slash) slash = strrchr(rom_dir, '\\');
	if(slash) *slash = 0; else snprintf(rom_dir, sizeof(rom_dir), ".");

	if(!environ_cb(RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY, &savedir) || !savedir)
		environ_cb(RETRO_ENVIRONMENT_GET_SYSTEM_DIRECTORY, &sysdir);
	snprintf(save_root, sizeof(save_root), "%s/varvara", savedir ? savedir : (sysdir ? sysdir : rom_dir));
	MKDIR(save_root);

	check_variables();
	return machine_boot() != 0;
}

RETRO_API bool retro_load_game_special(unsigned t, const struct retro_game_info *i, size_t n)
{
	(void)t; (void)i; (void)n;
	return false;
}

RETRO_API void retro_unload_game(void) { machine_free(); }

RETRO_API void retro_reset(void) { machine_boot(); }

RETRO_API void retro_run(void)
{
	static int16_t abuf[FRAMES_PER_RUN * 2];
	bool updated = false;
	int ch;

	if(environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE_UPDATE, &updated) && updated)
		check_variables();

	if(shutdown_requested) {
		shutdown_requested = 0;
		environ_cb(RETRO_ENVIRONMENT_SHUTDOWN, NULL);
	}

	if(!halted) {
		process_input();
		uxn_eval(PEEK2(dev + 0x20)); /* screen vector, 60Hz */
	}

	audio_mix(abuf, FRAMES_PER_RUN);
	for(ch = 0; ch < 4; ch++) {
		if(chan[ch].ended) {
			chan[ch].ended = 0;
			uxn_eval(PEEK2(dev + 0x30 + ch * 0x10));
		}
	}
	audio_batch_cb(abuf, FRAMES_PER_RUN);

	if(geometry_changed) {
		struct retro_system_av_info av;
		retro_get_system_av_info(&av);
		environ_cb(RETRO_ENVIRONMENT_SET_GEOMETRY, &av.geometry);
	}
	screen_render();
	if(osk_open) osk_draw();
	video_cb(framebuffer, scr_w, scr_h, (size_t)scr_w * sizeof(Uint32));
}

/* ------------------------------------------------------------------ */
/* Save states                                                         */
/* Fixed size: all RAM banks, devices, stacks, both screen layers packed */
/* as 4 bits per pixel at the maximum screen size, and audio channels.  */

#define STATE_MAGIC 0x56525631u /* "VRV1" */

typedef struct {
	Uint8 *p;
	size_t pos, cap;
	int writing, ok;
} StateBuf;

static void sio(StateBuf *b, void *data, size_t n)
{
	if(b->pos + n > b->cap) { b->ok = 0; return; }
	if(b->p) {
		if(b->writing) memcpy(b->p + b->pos, data, n);
		else memcpy(data, b->p + b->pos, n);
	}
	b->pos += n;
}
#define SIO(b, x) sio((b), &(x), sizeof(x))

static void state_io(StateBuf *b)
{
	static Uint8 packed[SCREEN_MAX * SCREEN_MAX / 2];
	Uint32 magic = STATE_MAGIC;
	int32_t w = scr_w, h = scr_h;
	double cx = cursor_x, cy = cursor_y;
	size_t i, n;

	SIO(b, magic);
	if(!b->writing && b->p && magic != STATE_MAGIC) { b->ok = 0; return; }
	if(b->p && ram) sio(b, ram, (size_t)RAM_BANKS * BANK_SIZE);
	else b->pos += (size_t)RAM_BANKS * BANK_SIZE;
	SIO(b, dev);
	SIO(b, wst);
	SIO(b, rst);
	SIO(b, halted);
	SIO(b, chan);
	SIO(b, last_buttons);
	SIO(b, last_mouse_state);
	SIO(b, cx);
	SIO(b, cy);
	SIO(b, osk_open);
	SIO(b, osk_row);
	SIO(b, osk_col);
	SIO(b, osk_shift);
	SIO(b, osk_caps);
	SIO(b, w);
	SIO(b, h);

	if(b->writing && b->p) {
		n = (size_t)scr_w * scr_h;
		memset(packed, 0, sizeof(packed));
		for(i = 0; i < n; i++) {
			Uint8 v = (Uint8)((layer_fg[i] << 2) | layer_bg[i]);
			packed[i >> 1] |= (i & 1) ? v : (Uint8)(v << 4);
		}
	}
	sio(b, packed, sizeof(packed));
	if(!b->writing && b->p && b->ok) {
		if(w < 8 || h < 8 || w > SCREEN_MAX || h > SCREEN_MAX) { b->ok = 0; return; }
		if(w != scr_w || h != scr_h) screen_resize(w, h);
		n = (size_t)scr_w * scr_h;
		for(i = 0; i < n; i++) {
			Uint8 v = (i & 1) ? (packed[i >> 1] & 0xf) : (packed[i >> 1] >> 4);
			layer_fg[i] = v >> 2;
			layer_bg[i] = v & 3;
		}
		cursor_x = cx;
		cursor_y = cy;
		system_palette();
		file_reset(&files[0]);
		file_reset(&files[1]);
		keyq_r = keyq_w;
		geometry_changed = 1;
	}
}

RETRO_API size_t retro_serialize_size(void)
{
	StateBuf b = {NULL, 0, (size_t)-1, 1, 1};
	state_io(&b);
	return b.pos;
}

RETRO_API bool retro_serialize(void *data, size_t size)
{
	StateBuf b;
	if(!ram) return false;
	b.p = (Uint8 *)data; b.pos = 0; b.cap = size; b.writing = 1; b.ok = 1;
	state_io(&b);
	return b.ok;
}

RETRO_API bool retro_unserialize(const void *data, size_t size)
{
	StateBuf b;
	if(!ram) return false;
	b.p = (Uint8 *)data; b.pos = 0; b.cap = size; b.writing = 0; b.ok = 1;
	state_io(&b);
	return b.ok;
}

RETRO_API void retro_cheat_reset(void) {}
RETRO_API void retro_cheat_set(unsigned i, bool e, const char *c) { (void)i; (void)e; (void)c; }
RETRO_API unsigned retro_get_region(void) { return RETRO_REGION_NTSC; }
RETRO_API void *retro_get_memory_data(unsigned id) { (void)id; return NULL; }
RETRO_API size_t retro_get_memory_size(unsigned id) { (void)id; return 0; }
