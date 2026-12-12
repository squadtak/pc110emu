/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Chips & Technologies F65535 flat panel VGA controller (the IBM
 *          PC110 one).
 *
 *          A VGA core with the extension registers XR00-7F at 3D6h/3D7h
 *          (index/data). Reference: Chips 65535 data sheet rev. 2.0
 *          (emu/89G6405_65535A.pdf), "Extension Register Summary" and the
 *          XR descriptions.
 *
 *          There is no video BIOS file: the PC110's own video BIOS ("Chips
 *          65535 VGA 32KB BIOS Version 2.0.2", in the system flash at
 *          E0000h, mapped at C0000h by the chipset's ROMSET and shadowed
 *          there by POST; m_at_pc110.c) sets every mode and register.
 *
 *          Modelled:
 *            - XR register file: what reads back, the read-only XR00/XR01
 *              (C1h/DEh), data sheet reset values.
 *            - Memory: extended mapping (XR0B bit 0, XR10), packed chain-4
 *              (bit 2), dual mapping (bit 1, XR11), linear (bits 4/5, XR08),
 *              8-bit path (XR28 bit 4), 4bpp packed, high colour (XR06),
 *              XR0C/XR04 bit 2 (start address above 256 KiB), XR0D,
 *              XR16/XR17 overflow bits.
 *            - Clocks: the VCLK/MCLK synthesizer (XR30-33), the dot clock
 *              select (MSR / XR54 bits 3-2), the panel's own frame timing
 *              (XR1B, XR64-66) in flat panel mode (f65535_timing()).
 *            - Output: CRT or panel (XR51 bit 2), Panel Off (XR52 bit 3),
 *              Standby (XR52 bit 4 and the STNDBY# pin from PLUTO 06h bit
 *              7: nothing shown), the DAC off (XR06 bit 1),
 *              DPMS (XR73), the panel's power (PLUTO 06h bit 4), the dock's
 *              CRT sensed through the DAC comparator (3C2h bit 4), the
 *              machine's power switch.
 *            - Panel: size (XR1C/65/68), colour or grey (XR06), FRC and
 *              dither (XR4F/XR50), SmartMap and text enhancement (XR61),
 *              polarity (XR61/63 bit 7), horizontal/vertical compensation,
 *              centering and stretching (XR55-59, f65535_vmap()).
 *          Not modelled: XR44 and XR6C have no effect of their own (XR44
 *          is the video BIOS's flags; XR6C sets output drive, and its bit 1
 *          only reports the core voltage strap the BIOS uses to pick its
 *          3.3 V clock values), and the panel's own response (STN smear and
 *          contrast, by choice: each mode should look as it is meant to).
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <wchar.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/plat.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/device.h>
#include <86box/timer.h>
#include <86box/video.h>
#include <86box/vid_svga.h>
#include <86box/vid_svga_render.h>
#include "cpu.h"

typedef struct f65535_t {
    svga_t  svga;
    uint8_t xr_index;
    uint8_t xr[128];

    /* flat panel colour path, rebuilt when its settings change */
    uint32_t fp_key;          /* settings the tables were built for */
    uint8_t  fp_lut[4][256];  /* [2x2 dither position][8-bit level] -> shown level */
    uint32_t fp_geo;          /* panel geometry fp_buf was laid out for */
    uint32_t *fp_buf;         /* the panel frame, F65535_FP_MAXW x F65535_FP_MAXH */

    mem_mapping_t linear_mapping[3]; /* XR0B bit 4: the window at A25-A24 = 01, 10, 11 (or 00) */
    mem_mapping_t dual_mapping; /* XR0B bit 1: the window with two maps */
    int           dual;
    uint32_t      dual_bank[2], dual_half;
    uint32_t      lin_base;       /* first window claimed through f65535_ldev_hook */
    uint32_t      lin_size;
    int           lin_count;      /* how many windows (16 MB apart) */

    double vclk2;   /* CLK2, the VCLK VCO output (Hz) */
    double mclk;    /* the MCLK VCO output (Hz) */
    int    standby; /* Standby mode: STNDBY# low or XR52 bit 4 */
} f65535_t;

/* The 65535 is a local bus device: in its linear window it asserts LDEV#
   and the chipset leaves the cycle to it instead of decoding DRAM. The
   machine sets this to make that address range external. */
void (*f65535_ldev_hook)(uint32_t base, uint32_t size, int claim) = NULL;

static video_timings_t timing_f65535 = { .type = VIDEO_ISA, .write_b = 6, .write_w = 8, .write_l = 16, .read_b = 6, .read_w = 8, .read_l = 16 };

/* F65535_LOG=<file>: every XR write with the caller */
static FILE *f65535_logf = NULL;

static f65535_t *f65535_cur = NULL;

/* Whether a monitor loads the RGB outputs. On the PC110 they only go to the
   docking connector (DOCK_VGA_RED/GREEN/BLUE, schematic sheet 30), so this
   is "docked with a CRT on the dock". The 65535 has no monitor ID inputs;
   the video BIOS tells a CRT from none with the DAC comparator (3C2h bit 4,
   C000:30BB). With no load the outputs swing higher and the comparator
   trips at low DAC values, which svga models as cable_connected = 0. */
/* Whether the chip has power (the PC110's power switch). Without it neither
   the panel nor the dock's RGB outputs show anything. A power-on rebuilds
   the device (hard reset), which sets it back to 1. */
static int f65535_powered = 1;

/* Lines from PLUTO (register 06h; the video BIOS's power save calls, INT 10h
   AH=12h BL=94h/A4h, C000:2772/2C16):
   - bit 7 drives VGACONT_STNDBY# (schematic: PLUTO -> 65535 pin 11
     STNDBY#), 1 = low = Standby. The BIOS sets it last when it turns the
     display off, and on the way back clears it, waits about 0.5 s (port 61h
     bit 4, CX=8235h) and only then touches the chip again. On the real
     board the panel loses its power in Standby.
   - bit 4, used by the BIOS only in flat panel mode (XR51 bit 2 = 1,
     C000:2B6A), 1 = the panel dark. On the real board the panel stays
     powered and goes black (most likely the backlight, BKLIT_* on the
     schematic).
   The real board runs with 06h = 6Ch or 6Dh (both 0). */
static int f65535_stndby_pin  = 0; /* 1 = STNDBY# low */
static int f65535_panel_power = 1;

static void f65535_update_standby(f65535_t *f65535);

void
f65535_set_power(int on)
{
    f65535_powered = !!on;
}

void
f65535_set_stndby(int low)
{
    low = !!low;
    if (low == f65535_stndby_pin)
        return;
    f65535_stndby_pin = low;
    if (!f65535_cur)
        return;
    /* XR52 bit 4 (software Standby) "will also be reset when STNDBY# pin
       goes active (low)": the only way out of it */
    if (low)
        f65535_cur->xr[0x52] &= ~0x10;
    f65535_update_standby(f65535_cur);
}

void
f65535_set_panel_power(int on)
{
    on = !!on;
    if (on == f65535_panel_power)
        return;
    f65535_panel_power = on;
    if (f65535_cur)
        f65535_cur->svga.fullchange = changeframecount;
}

void
f65535_set_monitor(int connected)
{
    if (f65535_cur)
        f65535_cur->svga.cable_connected = !!connected;
}

static void
f65535_log(const char *fmt, ...)
{
    va_list ap;

    if (!f65535_logf)
        return;
    va_start(ap, fmt);
    vfprintf(f65535_logf, fmt, ap);
    va_end(ap);
}

/* ---- Flat panel colour path ------------------------------------------

   What the panel shows, per the data sheet ("Panel Format" registers):
   - XR51 bit 2 (Display Type) = 1: the flat panel logic drives the panel.
     With 0 (CRT) the panel gets no video; the RGB outputs (only on the
     dock) carry the picture. XR06 bit 1 turns the DAC off (panel only).
   - XR52 bit 3 (Panel Off) / bit 4 (software standby): no panel video.
   - XR06 bits 7-6: 11 colour (no reduction); otherwise the colour is
     reduced to one grey level: 00 NTSC weighting, 01 equal weighting,
     10 green only.
   - 8 bits per colour enter the panel logic (the 6-bit DAC value in bits
     7-2, or the 8-bit value with the palette bypassed in 15/16/24 bpp).
     XR4F bits 2-0 give how many msbs are used, XR50 bits 1-0 the gray
     scale method:
       no FRC        : 1-6 msbs (XR4F 1-6), 8 (XR4F 7) -> 2^n levels
       16-frame FRC  : 1-4 msbs (XR4F 1-4)  -> 2^n levels in time
       2-frame FRC   : 2-5 msbs (XR4F 2-5)  -> 2^n - 1 levels (3, 7, 15, 31)
     XR4F = 000 is not defined for any of them (and its reset value is
     undefined); it is passed through unreduced until the real value is
     known.
     Dither (XR50 bits 3-2: 01 = 256-colour modes only, 10 = all modes)
     uses the next 2 bits in a 2x2 pattern: 2 -> 5, 4 -> 13, 16 -> 61.
   The emulator shows the time average of the FRC frames (the panel's slow
   response integrates them), and the spatial dither as it is. Not
   modelled: the STN panel's own response/contrast, SmartMap (text mode,
   XR61 bit 0). */

/* 2x2 dither thresholds on the 2 bits below the used msbs */
static const uint8_t f65535_dither2x2[4] = { 0, 2, 3, 1 };

static void
f65535_fp_build(f65535_t *f65535, uint32_t key)
{
    uint8_t xr4f   = f65535->xr[0x4f];
    uint8_t xr50   = f65535->xr[0x50];
    int     dither = (key >> 24) & 1;
    int     n      = xr4f & 7;
    int     levels;
    int     shift;

    if (n == 0)
        xr50 = 0; /* undefined: no reduction (n = 8 below) */
    switch (xr50 & 3) {
        case 1: /* 16-frame FRC: n msbs, 2^n levels */
            if (n < 1)
                n = 1;
            if (n > 4)
                n = 4;
            levels = 1 << n;
            break;
        case 2: /* 2-frame FRC: n input msbs, 2^n - 1 levels */
            if (n < 2)
                n = 2;
            if (n > 5)
                n = 5;
            levels = (1 << n) - 1;
            break;
        default: /* no FRC */
            if (n == 7)
                n = 8;
            if (n < 1)
                n = 8; /* 000 is undefined; pass the colour through */
            levels = 1 << n;
            break;
    }
    shift = 8 - n;

    for (int pos = 0; pos < 4; pos++) {
        for (int v = 0; v < 256; v++) {
            int l = v >> shift;

            if (dither && (shift >= 2)) {
                int d = (v >> (shift - 2)) & 3;

                if (d > f65535_dither2x2[pos])
                    l++;
            }
            if (l > levels - 1)
                l = levels - 1;
            f65535->fp_lut[pos][v] = (uint8_t) ((l * 255 + (levels - 1) / 2) / (levels - 1));
        }
    }
    f65535->fp_key = key;
}

/* ---- Flat panel geometry ---------------------------------------------

   The panel has its own size: XR1C + 1 characters of 8 dots across,
   XR68 (+ XR65 bit 1 = bit 8, bit 6 = bit 9) + 1 lines. With FP
   compensation on (XR51 bit 6):
   - XR55 bit 0: horizontal compensation. Bit 2 forces 8-dot text (a 9-dot
     text mode loses its 9th column, 720 -> 640). Bit 1: automatic
     horizontal centering, else XR56 is the left border in characters
     (0 = none). SR01 bit 3 (dot clock / 2) doubling is already in the
     rendered line.
   - XR57 bit 0: vertical compensation. Bit 1: automatic vertical
     centering, else XR58 + XR59 bits 6-5 is the top border in lines
     (0 = none). Stretching: see f65535_vmap() (the PC110 BIOS turns it
     on with VEXPansion, CMOS 78h bit 3: XR57 = 27h, else 03h).
   Borders are black. The panel frame is kept in fp_buf (each line as it is
   drawn) and shown at vsync instead of the normal blit. */

#define F65535_FP_MAXW 1024
#define F65535_FP_MAXH 1024

static void
f65535_fp_size(f65535_t *f65535, int *w, int *h)
{
    *w = (f65535->xr[0x1c] + 1) * 8;
    *h = (f65535->xr[0x68] | ((f65535->xr[0x65] & 0x02) << 7) | ((f65535->xr[0x65] & 0x40) << 3)) + 1;
    if (*w > F65535_FP_MAXW)
        *w = F65535_FP_MAXW;
    if (*h > F65535_FP_MAXH)
        *h = F65535_FP_MAXH;
}

/* whether the flat panel shows video (else it is dark) */
static int
f65535_fp_on(f65535_t *f65535)
{
    /* XR52 bit 3 Panel Off, bit 4 / STNDBY# Standby, the panel's power */
    return (f65535->xr[0x51] & 0x04) && !(f65535->xr[0x52] & 0x18) && !f65535->standby && f65535_panel_power;
}

/* Whether the RGB outputs show a picture on a CRT (CRT mode, XR51 bit 2 =
   0). Dark with:
   - Panel Off (XR52 bit 3, "effective in both CRT and flat panel modes",
     the RAMDAC inactive) or Standby;
   - XR06 bit 1: the DAC disabled, RGB 3-stated;
   - XR73 bits 1/3: HSYNC or VSYNC held at the XR73 bit 0/2 level (DPMS);
     with a sync missing the monitor goes into its power saving state;
   - no monitor (the dock's CRT). */
static int
f65535_crt_on(f65535_t *f65535)
{
    return !(f65535->xr[0x51] & 0x04) && !(f65535->xr[0x52] & 0x18) && !f65535->standby &&
           !(f65535->xr[0x06] & 0x02) && !(f65535->xr[0x73] & 0x0a) && f65535->svga.cable_connected;
}

/* Vertical compensation (XR57 bit 0, with XR51 bit 6): how the source
   lines are laid out on the panel.
   - Text mode stretching (XR57 bit 2) works per character row (CR09 + 1
     lines): DS = double scanning, LI = line insertion (XR59 bits 3-0 minus
     1 lines after each row; with XR59 bit 7, hardware line replication,
     the inserted lines repeat font lines in the XR28 bit 7 pattern: 1 =
     line 0 twice more and line 15 once more, 0 = lines 1, 9 and 12 once
     more; else they are blank), TF = tall font (XR24 + 1 lines per row, the
     same replication pattern). XR57 bits 4-3 give the priority order:
     00 DS+LI, DS, LI; 01 DS+LI, LI, DS; 10 DS+TF, DS, TF; 11 DS+TF, TF, DS.
   - Otherwise graphics stretching (XR57 bit 5) for text and graphics: DS
     and LR = line replication (every XR5A + 1-th line, double scanned
     lines counted, is shown twice). XR57 bit 6: 0 DS+LR, DS, LR; 1 DS+LR,
     LR, DS.
   The first choice that fits on the panel is used; none fits -> no
   stretching. Then the image is centred (bit 1) or put at XR58/XR59
   bits 6-5. */
enum {
    F65535_V_NONE = 0,
    F65535_V_DS   = 1,
    F65535_V_LI   = 2, /* text: insertion / replication per row */
    F65535_V_LR   = 4  /* line replication */
};

typedef struct f65535_vmap_t {
    int method; /* F65535_V_* */
    int ch;     /* character row height (text) */
    int ins;    /* lines added per character row (LI/TF) */
    int rep;    /* LR: every rep-th line twice */
    int pat;    /* LI: replication pattern (-1 blank, 0 lines 1/9/12, 1 lines 0/0/15) */
    int hout;   /* height on the panel */
} f65535_vmap_t;

static int
f65535_vheight(const f65535_vmap_t *m, int h)
{
    int dscan = (m->method & F65535_V_DS) ? 2 : 1;

    if (m->method & F65535_V_LI)
        return (h / m->ch) * (m->ch * dscan + m->ins);
    if (m->method & F65535_V_LR)
        return (h * dscan) + ((h * dscan) / m->rep);
    return h * dscan;
}

static void
f65535_vmap(f65535_t *f65535, svga_t *svga, int h, int ph, f65535_vmap_t *m)
{
    uint8_t xr57 = f65535->xr[0x57];
    int     text = !(svga->gdcreg[6] & 1);
    int     order[3];

    memset(m, 0, sizeof(f65535_vmap_t));
    m->hout = h;
    if (!(f65535->xr[0x51] & 0x40) || !(xr57 & 0x01))
        return;

    m->ch  = (svga->crtc[9] & 0x1f) + 1;
    m->rep = (f65535->xr[0x5a] & 0x0f) + 1;
    m->pat = (f65535->xr[0x59] & 0x80) ? ((f65535->xr[0x28] & 0x80) ? 1 : 0) : -1;
    if (text && (xr57 & 0x04)) {
        if (xr57 & 0x10) { /* tall font: XR24 + 1 lines per row */
            m->ins = ((f65535->xr[0x24] & 0x1f) + 1) - m->ch;
            m->pat = (f65535->xr[0x28] & 0x80) ? 1 : 0;
        } else
            m->ins = (f65535->xr[0x59] & 0x0f) - 1;
        if (m->ins < 0)
            m->ins = 0;
        order[0] = F65535_V_DS | F65535_V_LI;
        order[1] = (xr57 & 0x08) ? F65535_V_LI : F65535_V_DS;
        order[2] = (xr57 & 0x08) ? F65535_V_DS : F65535_V_LI;
    } else if (xr57 & 0x20) {
        order[0] = F65535_V_DS | F65535_V_LR;
        order[1] = (xr57 & 0x40) ? F65535_V_LR : F65535_V_DS;
        order[2] = (xr57 & 0x40) ? F65535_V_DS : F65535_V_LR;
    } else
        return;

    for (int i = 0; i < 3; i++) {
        int hh;

        m->method = order[i];
        hh        = f65535_vheight(m, h);
        if (hh <= ph) {
            m->hout = hh;
            return;
        }
    }
    m->method = F65535_V_NONE;
    m->hout   = h;
}

/* panel rows for source line i: first row (relative) and count; *blank =
   number of blank rows that follow (LI without replication) */
static int
f65535_vrows(const f65535_vmap_t *m, int i, int *count, int *blank)
{
    int dscan = (m->method & F65535_V_DS) ? 2 : 1;

    *blank = 0;
    if (m->method & F65535_V_LI) {
        int row = i / m->ch;
        int l   = i % m->ch;
        int off = 0;
        int n   = dscan;

        if (m->pat >= 0) {
            /* replicated font lines take the inserted rows */
            for (int k = 0; k <= l; k++) {
                int c = 1;

                if (m->pat == 1)
                    c += ((k == 0) ? 2 : 0) + ((k == 15) ? 1 : 0);
                else
                    c += ((k == 1) || (k == 9) || (k == 12)) ? 1 : 0;
                if (k < l)
                    off += c * dscan;
                else
                    n = c * dscan;
            }
        } else {
            off = l * dscan;
            if (l == m->ch - 1)
                *blank = m->ins;
        }
        *count = n;
        return row * (m->ch * dscan + m->ins) + off;
    }
    if (m->method & F65535_V_LR) {
        int j   = i * dscan;
        int out = j + j / m->rep;

        *count = dscan;
        for (int k = 0; k < dscan; k++)
            if (((j + k + 1) % m->rep) == 0)
                (*count)++;
        return out;
    }
    *count = dscan;
    return i * dscan;
}

static void
f65535_render_post(svga_t *svga)
{
    f65535_t     *f65535 = (f65535_t *) svga->priv;
    uint8_t       xr06   = f65535->xr[0x06];
    uint8_t       xr51   = f65535->xr[0x51];
    uint8_t       xr55   = f65535->xr[0x55];
    uint8_t       xr57   = f65535->xr[0x57];
    int           y      = svga->displine + svga->y_add;
    int           w      = svga->hdisp;
    int           h      = svga->dispend;
    int           pw;
    int           ph;
    int           left = 0;
    int           top  = 0;
    int           nine;
    int           dac6;
    int           dither;
    int           row;
    int           count;
    int           blank;
    uint32_t      key;
    uint32_t      geo;
    uint32_t      inv;
    uint32_t     *p;
    f65535_vmap_t vm;

    if (!f65535_fp_on(f65535) || !f65535->fp_buf)
        return;
    if ((y < 0) || (y >= 2048) || !svga->monitor->target_buffer)
        return;
    /* the text renderers mark every line as drawn but draw only while
       fullchange is set */
    if (!(svga->gdcreg[6] & 1) && !svga->fullchange)
        return;
    p = &svga->monitor->target_buffer->line[y][svga->x_add];

    f65535_fp_size(f65535, &pw, &ph);

    /* a 9-dot text mode (SR01 bit 0 = 0, graphics off in GR06 bit 0) */
    nine = !(svga->gdcreg[6] & 1) && !(svga->seqregs[1] & 1);
    if ((xr51 & 0x40) && (xr55 & 0x01) && (xr55 & 0x04) && nine)
        w = (w / 9) * 8;
    else
        nine = 0;

    if ((xr51 & 0x40) && (xr55 & 0x01)) {
        if (xr55 & 0x02)
            left = (pw - w) / 2;
        else if (f65535->xr[0x56])
            left = (f65535->xr[0x56] + 1) * 8;
    }
    f65535_vmap(f65535, svga, h, ph, &vm);
    if ((xr51 & 0x40) && (xr57 & 0x01)) {
        int vtb = f65535->xr[0x58] | ((f65535->xr[0x59] & 0x60) << 3);

        if (xr57 & 0x02)
            top = (ph - vm.hout) / 2;
        else if (vtb)
            top = vtb + 1;
    }
    if (left < 0)
        left = 0;
    if (top < 0)
        top = 0;

    /* a new geometry: clear the borders and redraw every line */
    geo = ((uint32_t) left << 22) ^ ((uint32_t) top << 12) ^ ((uint32_t) w << 1) ^ ((uint32_t) h << 16) ^ ((uint32_t) pw << 8) ^ (uint32_t) ph ^
          ((uint32_t) vm.method << 28) ^ ((uint32_t) vm.hout << 19);
    if (geo != f65535->fp_geo) {
        f65535->fp_geo = geo;
        memset(f65535->fp_buf, 0, F65535_FP_MAXW * F65535_FP_MAXH * sizeof(uint32_t));
        svga->fullchange = changeframecount;
    }

    /* the palette feeds the panel with 6-bit values in 4/8 bpp modes */
    dac6   = (svga->bpp <= 8) && !(xr06 & 0x20);
    dither = ((f65535->xr[0x50] & 0x0c) == 0x08) ||
             (((f65535->xr[0x50] & 0x0c) == 0x04) && ((svga->attrregs[0x10] & 0x40) || (f65535->xr[0x28] & 0x10)));
    key    = 0x80000000 | (dither << 24) | (f65535->xr[0x4f] << 8) | f65535->xr[0x50];
    if (key != f65535->fp_key)
        f65535_fp_build(f65535, key);

    /* XR61 bit 7 (text) / XR63 bit 7 (graphics): inverted video output on
       the panel */
    inv = ((svga->gdcreg[6] & 1) ? (f65535->xr[0x63] & 0x80) : (f65535->xr[0x61] & 0x80)) ? 0xffffff : 0;

    row = top + f65535_vrows(&vm, svga->displine, &count, &blank);
    for (int r = 0; r < count + blank; r++) {
        int       py = row + r;
        uint32_t *q;

        if ((py < 0) || (py >= ph))
            break;
        q = &f65535->fp_buf[py * F65535_FP_MAXW];
        if (r >= count) {
            /* inserted blank line */
            memset(&q[left], 0, ((w < (pw - left)) ? w : (pw - left)) * sizeof(uint32_t));
            continue;
        }
        for (int x = 0, sx = 0; x < w; x++, sx++) {
            int            px = left + x;
            const uint8_t *lut;
            uint32_t       c;
            int            rr;
            int            g;
            int            b;

            if (nine && ((sx % 9) == 8))
                sx++; /* the 9th dot is not generated in 8-dot text */
            if (px >= pw)
                break;
            lut = f65535->fp_lut[((py & 1) << 1) | (px & 1)];
            c   = p[sx];
            rr  = (c >> 16) & 0xff;
            g   = (c >> 8) & 0xff;
            b   = c & 0xff;

            if (dac6) {
                /* back to the DAC's 6 bits, in bits 7-2 */
                rr = ((rr * 63 + 127) / 255) << 2;
                g  = ((g * 63 + 127) / 255) << 2;
                b  = ((b * 63 + 127) / 255) << 2;
            }
            switch (xr06 & 0xc0) {
                case 0x00: /* NTSC weighting */
                    rr = g = b = (rr * 77 + g * 151 + b * 28) >> 8;
                    break;
                case 0x40: /* equal weighting */
                    rr = g = b = (rr + g + b) / 3;
                    break;
                case 0x80: /* green only */
                    rr = b = g;
                    break;
                default: /* colour */
                    break;
            }
            q[px] = ((lut[rr] << 16) | (lut[g] << 8) | lut[b]) ^ inv;
        }
    }
}

/* Flat panel text mode: SmartMap and Text Enhancement (XR61, data sheet
   "SmartMap Control Register").
   - Text Enhancement (bit 6): attributes 07h and 0Fh are swapped.
   - SmartMap (bit 0): the colour lookup table (attribute palette) and the
     RAMDAC are bypassed; the 4-bit foreground / background colours are
     compared and, when they differ by less than the threshold (bits 4-1)
     and are not equal, moved apart by the shifts in XR62 (bits 3-0 the
     foreground, 7-4 the background: the greater one up, the smaller one
     down), clamped to 0-0Fh, or modulo 16 when bit 5 is set. The 4 bits
     then go to the panel. The data sheet gives a 4-to-6-bit wiring (Out0-2
     = In0-2, Out3 = In3, Out4-5 = In3), which with the 4-bit FRC (top bits)
     would leave 4 levels; the real board shows the 16 values as 16 even
     shades (SMSET's table: the backgrounds 0-F step up row by row), so the
     4 bits are taken as the level. On the PC110's colour panel the level
     shows on green only: with SmartMap on, the real panel shows black and
     shades of green (white turns bright green), and a CRT on the dock does
     not change (photos, 2026-11-18, hwnotes/photos/smset_real_*.jpg).
   The machine's BIOS leaves XR61 = 2Eh (both off); C&T's SMSET.COM turns
   them on. Drawn in place of the normal text renderer (render_override)
   only while the panel is the display (in CRT mode the normal renderer
   runs); the emulator shows one of the two in simultaneous mode. */
static void
f65535_text_override(void *priv)
{
    f65535_t *f65535 = f65535_cur;
    svga_t   *svga;
    uint8_t   xr61;
    uint32_t *p;
    int       xinc;
    int       x40;
    int       th;
    int       fs;
    int       bs;

    (void) priv;
    if (!f65535)
        return;
    svga = &f65535->svga;
    xr61 = f65535->xr[0x61];
    x40  = (svga->render == svga_render_text_40);
    if (!f65535_fp_on(f65535) || !(xr61 & 0x41) || (svga->attrregs[0x10] & 0x40)) {
        /* nothing to change: the normal renderer */
        svga->render_override = NULL;
        svga->render(svga);
        svga->render_override = f65535_text_override;
        return;
    }
    if (((svga->displine + svga->y_add) < 0) || !svga->monitor->target_buffer ||
        !svga->monitor->target_buffer->line[svga->displine + svga->y_add])
        return;
    if (svga->firstline_draw == 2000)
        svga->firstline_draw = svga->displine;
    svga->lastline_draw = svga->displine;
    if (!svga->fullchange)
        return;

    th = (xr61 >> 1) & 0x0f;
    fs = f65535->xr[0x62] & 0x0f;
    bs = f65535->xr[0x62] >> 4;
    p    = &svga->monitor->target_buffer->line[(svga->displine + svga->y_add) & 2047][svga->x_add & 2047];
    xinc = (svga->seqregs[1] & 1) ? 8 : 9;

    for (int x = 0; x < (svga->hdisp + svga->scrollcache); x += xinc << x40) {
        uint32_t addr = svga->remap_func(svga, svga->memaddr) & svga->vram_display_mask;
        int      drawcursor = ((svga->memaddr == svga->cursoraddr) && svga->cursorvisible && svga->cursoron);
        uint8_t  chr  = svga->vram[addr];
        uint8_t  attr = svga->vram[addr + 1];
        uint32_t charaddr;
        uint32_t c[2];
        int      fg;
        int      bg;
        uint8_t  dat;

        if (xr61 & 0x40) {
            if (attr == 0x07)
                attr = 0x0f;
            else if (attr == 0x0f)
                attr = 0x07;
        }
        charaddr = ((attr & 8) ? svga->charsetb : svga->charseta) + (chr * 128);
        if (drawcursor) {
            bg = attr & 15;
            fg = attr >> 4;
        } else {
            fg = attr & 15;
            bg = attr >> 4;
            if ((attr & 0x80) && (svga->attrregs[0x10] & 8)) {
                bg = (attr >> 4) & 7;
                if (svga->blink & 16)
                    fg = bg;
            }
        }
        if (xr61 & 0x01) {
            int d = (fg > bg) ? (fg - bg) : (bg - fg);

            if (d && (d < th)) {
                if (fg > bg) {
                    fg += fs;
                    bg -= bs;
                } else {
                    fg -= fs;
                    bg += bs;
                }
                if (xr61 & 0x20) {
                    fg &= 15;
                    bg &= 15;
                } else {
                    fg = (fg < 0) ? 0 : ((fg > 15) ? 15 : fg);
                    bg = (bg < 0) ? 0 : ((bg > 15) ? 15 : bg);
                }
            }
            for (int i = 0; i < 2; i++) {
                int in = i ? bg : fg;

                /* 16 even levels, green only (real board, 2026-11-18) */
                c[i] = (in * 17) << 8;
            }
        } else {
            c[0] = svga->pallook[svga->egapal[fg & svga->plane_mask] & svga->dac_mask];
            c[1] = svga->pallook[svga->egapal[bg & svga->plane_mask] & svga->dac_mask];
        }

        dat = svga->vram[charaddr + (svga->scanline << 2)];
        for (int xx = 0; xx < xinc; xx++) {
            int      on;
            uint32_t col;

            if (xx < 8)
                on = dat & (0x80 >> xx);
            else
                on = ((chr & ~0x1f) == 0xc0) && (svga->attrregs[0x10] & 4) && (dat & 1);
            col = on ? c[0] : c[1];
            if (x40) {
                p[xx * 2]     = col;
                p[xx * 2 + 1] = col;
            } else
                p[xx] = col;
        }
        svga->memaddr += 4;
        p += xinc << x40;
    }
    svga->memaddr &= svga->vram_display_mask;
}

/* vsync: show the panel frame. In CRT mode the picture goes to the dock's
   VGA connector and is shown as a CRT when a monitor shows it
   (f65535_crt_on); otherwise the screen is dark (panel off, no monitor, DAC
   off, DPMS, Standby). */
static int
f65535_blit_hook(svga_t *svga)
{
    f65535_t *f65535 = (f65535_t *) svga->priv;
    int       on     = f65535_fp_on(f65535);
    int       pw;
    int       ph;

    if (!f65535_powered)
        on = 0; /* no power: dark, CRT included */
    else if (f65535_crt_on(f65535))
        return 0; /* the CRT */
    if (!svga->monitor->target_buffer || !f65535->fp_buf)
        return 0;

    f65535_fp_size(f65535, &pw, &ph);
    if ((pw != svga->monitor->mon_xsize) || (ph != svga->monitor->mon_ysize) || video_force_resize_get_monitor(svga->monitor_index)) {
        svga->monitor->mon_xsize = pw;
        svga->monitor->mon_ysize = ph;
        set_screen_size_monitor(pw, ph, svga->monitor_index);
        if (video_force_resize_get_monitor(svga->monitor_index))
            video_force_resize_set_monitor(0, svga->monitor_index);
    }
    for (int y = 0; y < ph; y++) {
        uint32_t *d = &svga->monitor->target_buffer->line[y][0];

        if (on)
            memcpy(d, &f65535->fp_buf[y * F65535_FP_MAXW], pw * sizeof(uint32_t));
        else
            memset(d, 0, pw * sizeof(uint32_t));
    }
    video_blit_memtoscreen_monitor(0, 0, pw, ph, svga->monitor_index);
    return 1;
}

/* Writable bits of each XR (0 = reserved / read only). From the "Bits" and
   "Reset" columns of the register summary; registers listed as reserved
   keep what is written, as the data sheet marks several of them R/W
   ("Reserved (R/W)") and the BIOS is not known to depend on it. */
static uint8_t
f65535_xr_wmask(uint8_t idx)
{
    switch (idx) {
        case 0x00: /* ChipVersion, R/O */
        case 0x01: /* Configuration, R/O (strap pins latched at RESET) */
            return 0x00;
        default:
            return 0xff;
    }
}

/* ---- Extended modes (data sheet "Extension Registers") ---------------

   Display memory: one 256K x 16 DRAM (U8, HM51W4260) = 512 KB on a 16-bit
   path (XR04 bits 1-0 = 01).
   - XR0B bit 0: extended mapping. The CPU window (A0000h, GR06) starts at
     XR10 = address bits 17-10 of a plane (1 KB steps in planar modes, 4 KB
     in packed pixel modes). Bit 1 = dual map: XR10 for the low half of the
     window, XR11 for the high half (f65535_dual_*).
   - XR0B bit 2: CPU address divide by 4 (mode 13 memory sequential = the
     packed chain 4 of svga).
   - XR0B bit 4: linear addressing (the A0000h-BFFFFh window is then not
     decoded), XR08 bits 7-3 = ADDHI and A23-A20 of the 512 KB (XR0B
     bit 5 = 0) / 1 MB window. The video BIOS modes 20h, 22h and 30h are
     linear (XR08 = C000:01CBh << 3 = 60h, 12 MB). ADDHI comes from BOWMAN
     (pin 87, schematic): A24 | A25, i.e. "at or above 16 MB" (rampatch's
     VGACHK on the real board). With XR08 bit 7 set the window therefore
     answers at 16, 32 and 48 MB + A23-A20 (all three seen on the real
     board, rampatch NOTES); the video BIOS of the "vb47" BIOS reports 47 MB
     (AX=5F10h BX=02F0h) and the Windows 95 C&T driver draws there. With
     bit 7 clear only A25-A24 = 00 matches. The original BIOS does not use
     linear addressing.
   - XR0C bits 1-0: start address bits 17-16. XR04 bit 2: CRTC address
     counter bits 16-17 (else the display wraps at 256 KB).
   - XR16/XR17: bit 10 of the vertical timings, bit 8 of the horizontal
     total.
   - XR28 bit 4: 8-bit video path for 256-colour modes other than 13h: one
     pixel per dot clock.
   - XR06 bits 3-2: 00 4/8 bpp, 01 16 bpp 5-5-5, 10 24 bpp, 11 16 bpp
     5-6-5 (palette bypassed).
   - XR0D bit 0: LSB of the offset (CR13).
   - XR61-63: SmartMap, text enhancement, output polarity (panel; see
     f65535_text_override and f65535_render_post).
   Not modelled: XR0D bit 1 (alternate offset), the CGA/Hercules emulation
   (XR14), the alternate (XR18-1F) CRT emulation timings. */

static void
f65535_recalc_mapping(f65535_t *f65535)
{
    svga_t *svga = &f65535->svga;
    uint8_t xr0b = f65535->xr[0x0b];

    svga->packed_chain4 = !!(xr0b & 0x04);
    svga->chain4        = !!(svga->seqregs[4] & 0x08);
    svga->fast          = (svga->gdcreg[8] == 0xff && !(svga->gdcreg[3] & 0x18) && !svga->gdcreg[1]) &&
                 ((svga->chain4 && (svga->packed_chain4 || svga->force_old_addr)) || svga->fb_only) && !(svga->adv_flags & FLAG_ADDR_BY8);

    if (xr0b & 0x01) {
        uint32_t base = f65535->xr[0x10] << 10;

        if (svga->chain4 && svga->packed_chain4)
            base <<= 2; /* packed pixel: 4 KB steps */
        svga->read_bank = svga->write_bank = base;
    } else
        svga->read_bank = svga->write_bank = 0;

    /* XR0B bit 1: dual map. The window is split: the low half uses XR10,
       the high half XR11 (GR06 = 00: A0000-AFFFF / B0000-BFFFF, 01:
       A0000-A7FFF / A8000-AFFFF; "don't care" in the B0000/B8000 maps,
       which stay single). Done with two mappings in front of the svga
       window that set the bank for each access. */
    f65535->dual = (xr0b & 0x01) && (xr0b & 0x02) && !(xr0b & 0x10) && !(svga->gdcreg[6] & 0x08);
    if (f65535->dual) {
        uint32_t lo   = f65535->xr[0x10] << 10;
        uint32_t hi   = f65535->xr[0x11] << 10;
        uint32_t half = (svga->gdcreg[6] & 0x04) ? 0x8000 : 0x10000;

        if (svga->chain4 && svga->packed_chain4) {
            lo <<= 2;
            hi <<= 2;
        }
        /* svga adds the bank to the offset in the window; the high map's
           offset starts at "half", so take it off again */
        f65535->dual_bank[0] = lo;
        f65535->dual_bank[1] = hi - half;
        f65535->dual_half    = half;
    }

    if (xr0b & 0x10) {
        uint32_t base  = ((f65535->xr[0x08] & 0x78) << 17) | ((f65535->xr[0x08] & 0x80) ? 0x1000000 : 0);
        uint32_t size  = (xr0b & 0x20) ? 0x100000 : 0x80000;
        int      count = (f65535->xr[0x08] & 0x80) ? 3 : 1; /* ADDHI = A24 | A25 */

        if ((base != f65535->lin_base) || (size != f65535->lin_size) || (count != f65535->lin_count)) {
            for (int i = 0; f65535_ldev_hook && (i < f65535->lin_count); i++)
                f65535_ldev_hook(f65535->lin_base + (i << 24), f65535->lin_size, 0);
            f65535->lin_base  = base;
            f65535->lin_size  = size;
            f65535->lin_count = count;
            for (int i = 0; f65535_ldev_hook && (i < count); i++)
                f65535_ldev_hook(base + (i << 24), size, 1);
        }
        for (int i = 0; i < 3; i++) {
            if (i < count)
                mem_mapping_set_addr(&f65535->linear_mapping[i], base + (i << 24), size);
            else
                mem_mapping_disable(&f65535->linear_mapping[i]);
        }
        /* "1 Linear Addressing Enabled" replaces "0 Standard VGA (A0000 -
           BFFFF) memory space decoded" */
        mem_mapping_disable(&svga->mapping);
    } else {
        for (int i = 0; i < 3; i++)
            mem_mapping_disable(&f65535->linear_mapping[i]);
        for (int i = 0; f65535_ldev_hook && (i < f65535->lin_count); i++)
            f65535_ldev_hook(f65535->lin_base + (i << 24), f65535->lin_size, 0);
        f65535->lin_base = f65535->lin_size = 0;
        f65535->lin_count = 0;
        mem_mapping_disable(&f65535->dual_mapping);
        switch (svga->gdcreg[6] & 0x0c) {
            case 0x00:
                mem_mapping_set_addr(&svga->mapping, 0xa0000, 0x20000);
                break;
            case 0x04:
                mem_mapping_set_addr(&svga->mapping, 0xa0000, 0x10000);
                break;
            case 0x08:
                mem_mapping_set_addr(&svga->mapping, 0xb0000, 0x08000);
                break;
            default:
                mem_mapping_set_addr(&svga->mapping, 0xb8000, 0x08000);
                break;
        }
        if (f65535->dual) {
            mem_mapping_disable(&svga->mapping);
            mem_mapping_set_addr(&f65535->dual_mapping, 0xa0000, (svga->gdcreg[6] & 0x04) ? 0x10000 : 0x20000);
        }
    }
}

/* the dual-map window: pick the bank by the half of the window */
static inline void
f65535_dual_bank(f65535_t *f65535, uint32_t addr)
{
    svga_t  *svga = &f65535->svga;
    uint32_t b    = f65535->dual_bank[((addr - 0xa0000) >= f65535->dual_half) ? 1 : 0];

    svga->read_bank = svga->write_bank = b;
}

static uint8_t
f65535_dual_readb(uint32_t addr, void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;

    f65535_dual_bank(f65535, addr);
    return svga_read(addr, &f65535->svga);
}

static uint16_t
f65535_dual_readw(uint32_t addr, void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;

    f65535_dual_bank(f65535, addr);
    return svga_readw(addr, &f65535->svga);
}

static uint32_t
f65535_dual_readl(uint32_t addr, void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;

    f65535_dual_bank(f65535, addr);
    return svga_readl(addr, &f65535->svga);
}

static void
f65535_dual_writeb(uint32_t addr, uint8_t val, void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;

    f65535_dual_bank(f65535, addr);
    svga_write(addr, val, &f65535->svga);
}

static void
f65535_dual_writew(uint32_t addr, uint16_t val, void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;

    f65535_dual_bank(f65535, addr);
    svga_writew(addr, val, &f65535->svga);
}

static void
f65535_dual_writel(uint32_t addr, uint32_t val, void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;

    f65535_dual_bank(f65535, addr);
    svga_writel(addr, val, &f65535->svga);
}

/* GR05 bit 6 (256-colour shift) with AR10 bit 6 = 0 (4-bit PEL): each
   byte is two 4-bit pixels, high nibble first, through the attribute
   palette. The video BIOS linear 16-colour modes (20h, 22h) use it. */
static void
f65535_render_4bpp_packed(svga_t *svga)
{
    uint32_t *p;
    uint32_t  changed_addr;

    if ((svga->displine + svga->y_add) < 0)
        return;

    changed_addr = svga->remap_func(svga, svga->memaddr);
    if (!svga->changedvram[changed_addr >> 12] && !svga->changedvram[(changed_addr >> 12) + 1] && !svga->fullchange)
        return;

    p = &svga->monitor->target_buffer->line[svga->displine + svga->y_add][svga->x_add];
    if (svga->firstline_draw == 2000)
        svga->firstline_draw = svga->displine;
    svga->lastline_draw = svga->displine;

    for (int x = 0; x <= svga->hdisp; x += 8) {
        uint32_t addr = svga->remap_func(svga, svga->memaddr);
        uint32_t dat  = *(uint32_t *) (&svga->vram[addr & svga->vram_display_mask]);

        for (int i = 0; i < 4; i++) {
            uint8_t b = (dat >> (i * 8)) & 0xff;

            p[i * 2]     = svga->pallook[svga->egapal[(b >> 4) & svga->plane_mask]];
            p[i * 2 + 1] = svga->pallook[svga->egapal[b & 0x0f & svga->plane_mask]];
        }
        svga->memaddr += 4;
        p += 8;
    }
    svga->memaddr &= svga->vram_display_mask;
}

/* ---- Clocks (data sheet "Clock Synthesizer", XR30-33) ------------------

   Two PLLs from FREF = 14.31818 MHz (the PC110's 14.318 MHz oscillator;
   XR01 bit 4 = 1: internal synthesis), one for the video clock (VCLK) and
   one for the memory clock (MCLK):
     FOUT = FREF * 4 * M / (PSN * N * 2^P)
   M = XR31[6:0] + 2, N = XR32[6:0] + 2, PSN = 4 (XR30 bit 0 = 0) or 1, P =
   XR30[3:1]. The register page gives P = 000-111 as divide by 1-128 and is
   used here; the functional description's table has 101 = 3, which the
   video BIOS never uses (its panel clock has P = 2, MCLK P = 1).
   XR30-32 go to the VCO picked by XR33 bit 5 (0 VCLK, 1 MCLK) when XR32 is
   written. The VCLK VCO is CLK2; CLK0/CLK1 are the fixed 25.175/28.322
   MHz. MSR bits 3-2 pick the dot clock in CRT mode, XR54 bits 3-2 in flat
   panel mode. CLK3 (11) is not described for the 65535; it is taken as
   CLK2. XR33 bit 4 = 1: MCLK / 2 is the video clock. MCLK starts at 60
   MHz ("On reset the MCLK is initialized to a 60MHz output"); the VCLK
   VCO's reset value is not given and is taken from XR30-32 = 00h.
   The FCR bit 1-0 / XR54 bit 5-4 variations of the clock select are not
   modelled (the BIOS leaves them 0).

   In flat panel mode (XR51 bit 2 = 1) the frame timing is the panel's: "used
   in all flat panel modes" XR1B (FP horizontal total, + 5 characters),
   XR64/XR65 (FP vertical total, + 2 lines) and XR66/XR65 (FP vertical sync
   start, + 1). The PC110's panel (data sheet Table #3, 640x480 DD) runs
   with XR1B = 59h, XR64/65 = E4h/07h at CLK2 = 15.0 MHz: 94 x 8 dots by 486
   lines, about 41 Hz. With text compression (XR55 bits 0 and 2, 9-dot text
   shown with 8 dots) a character takes 8 dots. The vertical sync lasts
   (XR67 - XR66) & 0Fh lines (1 on the PC110). The real PC110 measures
   41.04 Hz and a 50 us vertical sync in modes 03h, 12h and 13h
   (VSYNC.COM). Not modelled: the split of the line into display and
   blanking (the CRTC's is kept). */
#define F65535_FREF 14318180.0

static double
f65535_vco(uint8_t r30, uint8_t r31, uint8_t r32)
{
    double m   = (double) ((r31 & 0x7f) + 2);
    double n   = (double) ((r32 & 0x7f) + 2);
    double psn = (r30 & 0x01) ? 1.0 : 4.0;
    double p   = (double) (1 << ((r30 >> 1) & 0x07));

    return (F65535_FREF * 4.0 * m) / (psn * n * p);
}

static void
f65535_timing(f65535_t *f65535, svga_t *svga)
{
    const uint8_t *xr  = f65535->xr;
    int            fp  = !!(xr[0x51] & 0x04);
    int            sel = fp ? ((xr[0x54] >> 2) & 3) : ((svga->miscout >> 2) & 3);
    double         freq;

    if (xr[0x33] & 0x10)
        freq = f65535->mclk / 2.0;
    else if (sel == 0)
        freq = 25175000.0;
    else if (sel == 1)
        freq = 28322000.0;
    else
        freq = f65535->vclk2;
    if (freq < 1000000.0)
        freq = 1000000.0; /* keep the timer sane */
    svga->clock = (cpuclock * (double) (1ULL << 32)) / freq;
    svga->vsync_lines = 0;

    if (fp) {
        int ht = xr[0x1b] + 5;
        int vt = (xr[0x64] | ((xr[0x65] & 0x01) << 8) | ((xr[0x65] & 0x20) << 4)) + 2;
        int vs = (xr[0x66] | ((xr[0x65] & 0x04) << 6) | ((xr[0x65] & 0x80) << 2)) + 1;

        /* before the BIOS has set them (XR51 bit 2 then is 0 anyway), keep
           the CRTC's so the emulation does not stall */
        if ((ht > svga->hdisp_time) && (vt > svga->dispend) && (vs < vt)) {
            /* A line is ht characters at the panel clock. svga keeps
               counting a line as the CRTC's htotal x char_width dots
               (twice with SR01 bit 3); its horizontal blanking and
               overscan come from the CRTC, so the CRTC values stay and the
               dot time is set to give the panel's line time. */
            int    chw  = ((svga->char_width == 9) && (xr[0x51] & 0x40) && ((xr[0x55] & 0x05) == 0x05)) ? 8 : svga->char_width;
            double line = (double) ht * (double) chw * svga->clock;
            double dots = (double) svga->htotal * (double) svga->char_width * ((svga->seqregs[1] & 0x08) ? 2.0 : 1.0);

            svga->clock      = line / dots;
            svga->vtotal     = vt;
            svga->vsyncstart = vs;
            /* XR67 bits 3-0 = (XR66 + width) & 0Fh; the real PC110 shows
               one line (50 us, VSYNC.COM) */
            svga->vsync_lines = ((xr[0x67] - xr[0x66]) & 0x0f) ? ((xr[0x67] - xr[0x66]) & 0x0f) : 16;
            if (svga->vblankstart > vt)
                svga->vblankstart = vs;
        }
    }
}

static void
f65535_recalctimings(svga_t *svga)
{
    f65535_t *f65535 = (f65535_t *) svga->priv;
    uint8_t   xr16   = f65535->xr[0x16];
    uint8_t   xr17   = f65535->xr[0x17];

    if (xr16 & 0x01)
        svga->vtotal += 0x400;
    if (xr16 & 0x02)
        svga->dispend += 0x400;
    if (xr16 & 0x04)
        svga->vsyncstart += 0x400;
    if (xr16 & 0x10)
        svga->vblankstart += 0x400;
    if (xr16 & 0x40)
        svga->split += 0x400;
    if (xr17 & 0x01)
        svga->htotal += 0x100;

    f65535_timing(f65535, svga);

    svga->memaddr_latch |= (f65535->xr[0x0c] & 0x03) << 16;
    svga->vram_display_mask = (f65535->xr[0x04] & 0x04) ? svga->vram_mask : 0x3ffff;

    /* XR0D bit 0: the LSB of the offset (CR13), half a CR13 step (one
       character / 4 bytes) for word and doubleword modes. 86Box steps a
       row by CR13 << 3, so the half step is 4. Bit 1 (LSB of the alternate
       offset XR1E) belongs to the CRT emulation timings, not modelled. */
    if (f65535->xr[0x0d] & 0x01) {
        svga->rowoffset = (svga->crtc[0x13] << 3) | 4;
        svga->adv_flags |= FLAG_NO_SHIFT3;
    } else
        svga->adv_flags &= ~FLAG_NO_SHIFT3;

    if (!(svga->gdcreg[6] & 1) || svga->override)
        return; /* text */

    switch (f65535->xr[0x06] & 0x0c) {
        case 0x04:
            svga->bpp    = 15;
            svga->render = svga_render_15bpp_highres;
            return;
        case 0x0c:
            svga->bpp    = 16;
            svga->render = svga_render_16bpp_highres;
            return;
        case 0x08:
            svga->bpp    = 24;
            svga->render = svga_render_24bpp_highres;
            return;
        default:
            break;
    }
    if ((svga->gdcreg[5] & 0x40) && !(svga->attrregs[0x10] & 0x40) && !(f65535->xr[0x28] & 0x10)) {
        svga->bpp    = 4;
        svga->render = f65535_render_4bpp_packed;
        return;
    }
    /* 256-colour Super VGA modes: the 8-bit path, one pixel per dot (the
       video BIOS modes leave GR05 = 00h: "GR05 bit-5 must be 0 if this
       bit is set") */
    if (f65535->xr[0x28] & 0x10) {
        svga->bpp    = 8;
        svga->render = svga_render_8bpp_highres;
    }
}

static void
f65535_out(uint16_t addr, uint8_t val, void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;
    svga_t   *svga   = &f65535->svga;
    uint8_t   old;
    uint8_t   mask;

    /* XRX/XR: fixed at 3D6h/3D7h, not moved by the mono/colour selection
       ("always enabled after reset (at 3D6/3D7h)", data sheet) */
    if (addr == 0x3d6) {
        f65535->xr_index = val & 0x7f;
        return;
    }
    if (addr == 0x3d7) {
        mask = f65535_xr_wmask(f65535->xr_index);
        old  = f65535->xr[f65535->xr_index];
        f65535->xr[f65535->xr_index] = (old & ~mask) | (val & mask);
        switch (f65535->xr_index) {
            case 0x52:
                /* bit 4: software Standby */
                f65535_update_standby(f65535);
                fallthrough;
            case 0x06:
            case 0x28:
            case 0x4f:
            case 0x50:
            case 0x51:
            case 0x53:
            case 0x55:
            case 0x73:
                /* the panel colour path or the output changes: redraw
                   every line */
                svga->fullchange = changeframecount;
                svga_recalctimings(svga);
                break;
            case 0x32:
                /* XR30-32 go to the VCO XR33 bit 5 points at */
                if (f65535->xr[0x33] & 0x20)
                    f65535->mclk = f65535_vco(f65535->xr[0x30], f65535->xr[0x31], f65535->xr[0x32]);
                else
                    f65535->vclk2 = f65535_vco(f65535->xr[0x30], f65535->xr[0x31], f65535->xr[0x32]);
                svga_recalctimings(svga);
                break;
            case 0x04:
            case 0x0c:
            case 0x0d:
            case 0x16:
            case 0x17:
            case 0x1b:
            case 0x33:
            case 0x54:
            case 0x64:
            case 0x65:
            case 0x66:
            case 0x67:
                svga_recalctimings(svga);
                break;
            case 0x61:
            case 0x62:
            case 0x63:
                /* SmartMap, text enhancement, output polarity: redraw */
                svga->fullchange = changeframecount;
                break;
            case 0x08:
            case 0x0b:
            case 0x10:
            case 0x11:
                f65535_recalc_mapping(f65535);
                break;
            default:
                break;
        }
        f65535_log("XR%02X = %02X at %04X:%04X", f65535->xr_index, val, CS, cpu_state.pc);
        for (int k = 0; k < 16; k += 2)
            f65535_log(" %04X", mem_readw_phys(ss + SP + k));
        f65535_log("\n");
        return;
    }

    if (((addr & 0xfff0) == 0x3d0 || (addr & 0xfff0) == 0x3b0) && !(svga->miscout & 1))
        addr ^= 0x60;

    switch (addr) {
        case 0x3d4:
            svga->crtcreg = val & 0x3f;
            return;
        case 0x3d5:
            if (svga->crtcreg & 0x20)
                return;
            if ((svga->crtcreg < 7) && (svga->crtc[0x11] & 0x80))
                return;
            if ((svga->crtcreg == 7) && (svga->crtc[0x11] & 0x80))
                val = (svga->crtc[7] & ~0x10) | (val & 0x10);
            old                       = svga->crtc[svga->crtcreg];
            svga->crtc[svga->crtcreg] = val;
            if (old != val) {
                if (svga->crtcreg < 0xe || svga->crtcreg > 0x10) {
                    if ((svga->crtcreg == 0xc) || (svga->crtcreg == 0xd)) {
                        svga->fullchange    = 3;
                        svga->memaddr_latch = ((svga->crtc[0xc] << 8) | svga->crtc[0xd]) + ((svga->crtc[8] & 0x60) >> 5);
                    } else {
                        svga->fullchange = changeframecount;
                        svga_recalctimings(svga);
                    }
                }
            }
            return;

        case 0x3d6: /* 3B6h/3B7h in mono mode: MDA/Hercules, not decoded */
        case 0x3d7:
            return;

        default:
            break;
    }
    svga_out(addr, val, svga);
    /* SR04 (chain 4) and the GR registers change the CPU mapping */
    if ((addr == 0x3c5) || (addr == 0x3cf))
        f65535_recalc_mapping(f65535);
}

static uint8_t
f65535_in(uint16_t addr, void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;
    svga_t   *svga   = &f65535->svga;
    uint8_t   ret    = 0xff;

    if (addr == 0x3d6)
        return f65535->xr_index;
    if (addr == 0x3d7)
        return f65535->xr[f65535->xr_index];

    if (((addr & 0xfff0) == 0x3d0 || (addr & 0xfff0) == 0x3b0) && !(svga->miscout & 1))
        addr ^= 0x60;

    switch (addr) {
        case 0x3d4:
            ret = svga->crtcreg;
            break;
        case 0x3d5:
            /* real PC110: CR19-1F and CR20-27 read 00h except CR22, the
               CPU latch (VGA) */
            if (svga->crtcreg == 0x22)
                ret = svga->latch.b[svga->gdcreg[0x04] & 0x03];
            else if (svga->crtcreg < 0x20)
                ret = svga->crtc[svga->crtcreg];
            else
                ret = 0x00;
            break;
        case 0x3c1:
            /* real PC110: the palette registers AR00-0F read 00h while the
               palette address source (index bit 5) is set */
            if (svga->attr_palette_enable && (svga->attraddr < 0x10))
                ret = 0x00;
            else
                ret = svga_in(addr, svga);
            break;
        case 0x3c5:
            ret = svga_in(addr, svga);
            /* SR04 bits 7-4 and 0 are reserved (0) and not stored (data
               sheet; the real PC110 reads 02h in mode 3, where the BIOS
               mode table writes 03h) */
            if (svga->seqaddr == 0x04)
                ret &= 0x0e;
            break;
        case 0x3c2:
            /* real PC110: bits 6-5 read 1 (feature inputs, not connected) */
            ret = svga_in(addr, svga) | 0x60;
            break;
        case 0x3d6: /* 3B6h/3B7h in mono mode: MDA/Hercules, not decoded */
        case 0x3d7:
            break;
        default:
            ret = svga_in(addr, svga);
            break;
    }

    return ret;
}

/* Standby: STNDBY# low or XR52 bit 4. Nothing is shown. The data sheet has
   the CPU interface inactive too, but the real PC110 in Standby (VPWR.COM,
   after BL=A4h AL=2, PLUTO 06h = EDh) reads 3CCh = 67h, XR00 = C1h and the
   text at B800:0000 as usual, so the CPU keeps its access here. */
static void
f65535_update_standby(f65535_t *f65535)
{
    svga_t *svga = &f65535->svga;
    int     sb   = f65535_stndby_pin || (f65535->xr[0x52] & 0x10);

    if (sb == f65535->standby)
        return;
    f65535->standby = sb;
    svga->fullchange = changeframecount;
}

static void
f65535_reset(void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;

    /* Reset values from the data sheet's register summary; bits it gives as
       "x" (undefined) start at 0. The BIOS writes what it uses.
       XR00 (ChipVersion, 1100rrrr) and XR01 (configuration straps latched
       at RESET) are read only; C1h/DEh are the values read on a real PC110
       (emu/pc110_regs.json). That dump is from a machine with the TFT
       upgrade video BIOS (flasher/vpatch.asm), so its other XR values are
       not used. */
    static const struct { uint8_t i, v; } xr_init[] = {
        { 0x00, 0xc1 }, { 0x01, 0xde }, /* real chip */
        { 0x03, 0x02 },                 /* CPUInterfaceControl2 ??00??10 (real: 02h) */
        { 0x5b, 0x71 },                 /* PowerSequencingDelay 01110001 */
        { 0x60, 0x83 },                 /* BlinkRateControl 10000011 */
        { 0x63, 0x40 },                 /* SmartMap colour mapping x1xxxxxx */
        /* "x" (undefined) at reset, never written by the BIOS: the values
           the real PC110 reads (XRDUMP, hwnotes/XRDUMP_real_2026-11-17.TXT) */
        { 0x18, 0xff }, { 0x1d, 0x7f }, { 0x1e, 0xff },
        { 0x3a, 0xff }, { 0x3b, 0xff }, { 0x3c, 0xff },
        { 0x3d, 0xff }, { 0x3e, 0xff }, { 0x3f, 0xff },
        { 0x46, 0xff },
        { 0x7f, 0x3c }                  /* Diagnostic 00xxxx00 */
    };

    f65535->xr_index = 0;
    memset(f65535->xr, 0x00, sizeof(f65535->xr));
    for (int i = 0; i < (int) (sizeof(xr_init) / sizeof(xr_init[0])); i++)
        f65535->xr[xr_init[i].i] = xr_init[i].v;
    f65535->mclk    = 60000000.0;
    f65535->vclk2   = f65535_vco(0x00, 0x00, 0x00);
    f65535->standby = f65535_stndby_pin;
    f65535_recalc_mapping(f65535);
}

static void *
f65535_init(const device_t *info)
{
    f65535_t   *f65535 = calloc(1, sizeof(f65535_t));
    const char *lf     = getenv("F65535_LOG");

    if (lf && !f65535_logf)
        f65535_logf = fopen(lf, "a");

    video_inform(VIDEO_FLAG_TYPE_SPECIAL, &timing_f65535);

    /* 512 KB of display memory (one 256K x 16 DRAM, U8) */
    svga_init(info, &f65535->svga, f65535, 1 << 19,
              f65535_recalctimings,
              f65535_in, f65535_out,
              NULL,
              NULL);
    f65535->svga.bpp         = 8;
    f65535->svga.decode_mask = f65535->svga.vram_mask; /* 512 KB: the linear window repeats */
    f65535->svga.miscout     = 0;
    f65535->svga.vga_enabled = 1;
    f65535->svga.cable_connected = 0; /* the machine sets it (f65535_set_monitor) */
    f65535->svga.render_post     = f65535_render_post;
    f65535->svga.render_override = f65535_text_override;
    f65535->svga.blit_hook       = f65535_blit_hook;
    f65535->fp_buf               = calloc(F65535_FP_MAXW * F65535_FP_MAXH, sizeof(uint32_t));
    f65535_cur     = f65535;
    f65535_powered = 1;

    io_sethandler(0x03a0, 0x0040, f65535_in, NULL, NULL, f65535_out, NULL, NULL, f65535);

    for (int i = 0; i < 3; i++) {
        mem_mapping_add(&f65535->linear_mapping[i], 0, 0,
                        svga_readb_linear, svga_readw_linear, svga_readl_linear,
                        svga_writeb_linear, svga_writew_linear, svga_writel_linear,
                        NULL, MEM_MAPPING_EXTERNAL, &f65535->svga);
        mem_mapping_disable(&f65535->linear_mapping[i]);
    }
    mem_mapping_add(&f65535->dual_mapping, 0xa0000, 0x20000,
                    f65535_dual_readb, f65535_dual_readw, f65535_dual_readl,
                    f65535_dual_writeb, f65535_dual_writew, f65535_dual_writel,
                    NULL, MEM_MAPPING_EXTERNAL, f65535);
    mem_mapping_disable(&f65535->dual_mapping);

    f65535_reset(f65535);

    return f65535;
}

static void
f65535_close(void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;

    svga_close(&f65535->svga);
    free(f65535->fp_buf);
    if (f65535_cur == f65535)
        f65535_cur = NULL;
    if (f65535_logf) {
        fclose(f65535_logf);
        f65535_logf = NULL;
    }

    free(f65535);
}

static void
f65535_speed_changed(void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;

    svga_recalctimings(&f65535->svga);
}

static void
f65535_force_redraw(void *priv)
{
    f65535_t *f65535 = (f65535_t *) priv;

    f65535->svga.fullchange = changeframecount;
}

const device_t f65535_onboard_device = {
    .name          = "Chips & Technologies F65535 (On-Board)",
    .internal_name = "f65535_onboard",
    .flags         = DEVICE_ISA,
    .local         = 0,
    .init          = f65535_init,
    .close         = f65535_close,
    .reset         = f65535_reset,
    .available     = NULL,
    .speed_changed = f65535_speed_changed,
    .force_redraw  = f65535_force_redraw,
    .config        = NULL
};
