/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Emulation of the IBM Palm Top PC 110 (Japan, 1995):
 *          i486SX-S (SL Enhanced) 33 MHz, VLSI VL82C420 chipset,
 *          Chips & Technologies F65535 VGA, 256 KiB flash at C0000-FFFFF,
 *          4 MiB planar RAM plus a 4/8/16 MiB module.
 *
 *          The register model follows the hardware captures documented by
 *          the PC110_MiSTer project (https://github.com/ahmadexp/PC110_MiSTer).
 *          The BIOS image is used unmodified.
 *
 *          Flash/shadow model: the whole 256 KiB upper area is backed by a
 *          writable copy of the flash (the MiSTer core found the BIOS relies
 *          on writing its own ROM-addressed segments). Two decode aliases:
 *            - ROMSET (EC/ED 0Ch) = 19h: C0000-CFFFF shows E0000-EFFFF
 *              (the video BIOS stored in the flash at E0000h);
 *            - Easy-Setup window: E0000-FFFFF show the flash's lower
 *              128 KiB while EC/ED 11h/12h are 0 and planar 98h bit 2 is set.
 *          The flash keeps what is programmed into it: the array is saved
 *          in the NVR folder (<machine>_flash.bin) and comes back at the
 *          next start while the BIOS file it grew from is the same.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <86box/86box.h>
#include "cpu.h"
#include "x86.h" /* io_cycle_smi */
#include <86box/timer.h>
#include <86box/io.h>
#include <86box/device.h>
#include <86box/mem.h>
#include <86box/rom.h>
#include <86box/nvr.h>
#include <86box/fdd.h>
#include <86box/fdc.h>
#include <86box/serial.h>
#include <86box/sio.h>
#include <86box/pic.h>
#include <86box/smram.h>
#include <86box/fdc_ext.h>
#include <86box/hdc.h>
#include <86box/hdd.h>
#include <86box/hdc_ide.h>
#include <86box/sound.h>
#include <86box/snd_sb.h>
#include <86box/keyboard.h>
#include <86box/port_92.h>
#include <86box/video.h>
#include <86box/plat.h>
#include <86box/plat_unused.h>
#include <86box/machine.h>
#include <86box/thread.h>
#include <86box/pc110.h>

#define PC110_FLASH_SIZE 0x40000
#define PC110_FONT_SIZE  0x100000

/* Optional debug log of POST checkpoints and chipset decode changes:
   set the environment variable PC110_LOG to a file name. */
static FILE *pc110_logf = NULL;
static int   pc110_smmlog = 0;
/* PC110_ASICLOG=1: every access to BOWMAN (15EAh/15EBh) and PLUTO
   (35EAh/35EBh, 98h), with the index in use and the caller, for mapping
   their registers. Lines: "ASIC R|W <port> <index> <value> <CS:IP> <S|->" */
static int   pc110_asiclog = 0;
static int   pc110_smilog = 0;   /* PC110_SMILOG: only the software SMI requests (AX=5380h) */

static void
pc110_log(const char *fmt, ...)
{
    va_list ap;

    if (!pc110_logf)
        return;
    va_start(ap, fmt);
    vfprintf(pc110_logf, fmt, ap);
    va_end(ap);
}

typedef struct pc110_seg_t {
    struct pc110_t *dev;
    uint32_t        base; /* 0xc0000, 0xd0000, 0xe0000, 0xf0000 */
    mem_mapping_t   mapping;
} pc110_seg_t;

/* One 1 MiB slice of the CPU address space above 1 MiB, as decoded by the
   chipset's DRAM controller (see pc110_dram_update). */
typedef struct pc110_dram_t {
    struct pc110_t *dev;
    uint32_t        base;      /* CPU address of the slice */
    uint32_t        phys;      /* fast path: offset in ram[] of the slice */
    int             fast;      /* the slice reaches contiguous DRAM */
    uint32_t        bank_base; /* slow path: CPU address of the bank */
    uint8_t         bank, ct, rt; /* bank, and its programmed column/row bits */
    int             hang;      /* an access stops the machine (pc110_dram_hang) */
    mem_mapping_t   mapping;
} pc110_dram_t;

/* slice 0 = 0-640 KiB (the A0000-FFFFF window belongs to video, ROM and
   shadow RAM); slices 1-31 = 1-32 MiB: A25 is decoded, nothing above 32 MiB */
#define PC110_DRAM_SLICES 32

typedef struct pc110_t {
    /* The BIOS flash, U59 E28F002BX-T (256 KiB, 8-bit, top boot block),
       on the slot bus: CE# = the chipset's ROMCS#, A16-A0 = ISA A16-A0,
       A17 = PLUTO's BIOSROM_A17 (port 98h bit 2, inverted), WE# gated by
       PLUTO's BIOSROM_WE# (port 98h bit 3, and the bits 1-0 write lock),
       VPP 12 V from port 98h bit 3 (which also lifts RP# to VHH, unlocking
       the boot block). Schematic sheet 12, flasher/XPATCH_ANALYSIS.md. */
    uint8_t    *upper;       /* the flash array */
    uint8_t     flash_state; /* PC110_FLASH_* */
    uint8_t     flash_sr;    /* status register */
    uint8_t     flash_dirty; /* programmed or erased: saved on close */
    pc110_seg_t seg[4];      /* slot-bus view of C0000-FFFFF */
    mem_mapping_t flash_high; /* the ROM aliased at the top of the 4 GiB space */

    /* Optional 1 MiB Japanese font ROM, banked 8 KiB window. */
    uint8_t      *font;
    mem_mapping_t font_mapping;

    /* VL82C420 register banks (initial values: live captures). */
    uint8_t block2[256];
    uint8_t eced[256];
    uint8_t pcic[256];
    uint8_t pcic_irq[2]; /* IRQ raised by each slot's CSC interrupt, 0 = none */
    uint8_t ecb[32];
    uint8_t eca[64];
    uint8_t pos[8];

    uint8_t scamp_index, block2_index, eced_index, pcic_index;
    uint16_t smi_port; /* software SMI port mapped from block 2 84h/85h, 0 = none */
    uint8_t ecb_index, eca_index;
    uint8_t cfg22, cfg23;
    uint8_t pwr_unlock, pwr_step; /* CPUPWRMODE (22h) unlock, see pc110_write() */
    uint8_t scamp_gate, block2_gate, eced_gate, unlock_step;
    uint8_t planar_setup, planar_control;
    uint8_t font_bank, font_segment, font_enable;
    uint8_t ink_control, ink_data, ink_irq; /* MemoPad port, see pc110_ink_strobe() */
    uint8_t last_ckpt;

    /* Power-management device timers (block 2), see pc110_pm_tick(). */
    uint8_t    pm_count[6];
    uint8_t    pic_icw[2]; /* next ICW expected per PIC (block-2 shadows) */
    uint8_t    pit_rw[3];  /* PIT access mode per channel (control word bits 5-4) */
    uint8_t    pit_hi[3];  /* LSB/MSB flip-flop per channel */

    /* 82360SL internal bus unit (IBU) I/O registers, see pc110_ibu_read() */
    uint32_t io_wcycle;    /* the last I/O write cycle, in the SMFILO form */
    uint32_t smfilo;       /* SMFILO (700h): io_wcycle at the last I/O trap */

    /* Suspend to RAM (block 2 FFh = 82h) and resume, see pc110_resume() */
    uint8_t suspended, resume_pending;
    uint8_t powered_off; /* the power switch cut the power */
    uint8_t standby;     /* CPU stopped by a block 2 FDh read (standby) */
    uint8_t bus_hung;    /* CPU stopped for good by an access to RAS1 (pc110_dram_hang) */
    uint16_t idle_count; /* system idle timer (F2h:F3h), 4.096 s ticks */
    uint8_t  smi_armed;  /* 82360SL: SMI# may be asserted (until SMI_CLR, BDh) */
    uint16_t apwr_count; /* auto power-off timer (F0h:F1h), 4.096 s ticks */
    pc_timer_t apwr_warn; /* its warning timer (F4h, 128 ms units) */
    pc_timer_t smi_tick; /* software SMI timer (B6h bit 0, BFh, source B7h bit 0) */
    double     ssmi_total_us; /* its timeout when started / last BFh write */
    pc_timer_t stat_timer; /* status check timer (B6h bit 1, F6h s, source B7h bit 1) */
    uint8_t    stat_secs;
    uint8_t    lid_event; /* PLUTO 08h bit 2 = 0: the lid moved, until read */
    pc_timer_t lid_timer; /* the lid SMI, about 1 s after the lid moves */

    /* The outside world, set from the automation interface / a front end
       ("machine <name> [value]", pc110_control()). */
    uint8_t in_docked;   /* PLUTO 04h bits 4-3 = 0 when docked */
    uint8_t in_ext_fdd;  /* BOWMAN 01h bit 1 = 0 with the dock's floppy drive */
    uint8_t in_ac;       /* PLUTO 06h bit 1 and 09h bit 3 = 0 on AC power */
    uint8_t in_lid_open; /* PLUTO 08h bit 0 = 1 while the lid is open */
    uint8_t in_crt;      /* a CRT on the dock's VGA connector */
    pc_timer_t ui_timer; /* the panel window's requests (pc110_ui_poll) */

    /* DS1669 volume (sheet 22): wiper position 0-63 */
    uint8_t    vol_pos;
    double     vol_gain;
    pc_timer_t pm_timer;

    /* SMRAM: its own 64 KiB at 30000-3FFFF (SMBASE 30000h, entry 38000h),
       seen in SMM, or outside it while port 302h bit 3 is set (the BIOS
       opens it to install the handler, E000:90ABh). Otherwise 30000-3FFFF is
       ordinary RAM: the Easy-Setup loader copies code to 3000:0000. */
    smram_t *smram;
    uint16_t reg302;

    /* The chipset's RTC is DS12887 compatible (128 bytes at 70h/71h, 86Box's
       AT NVR). The 128-byte bank at 74h/76h is separate battery-backed
       storage; it is kept in the second half of the same NVR file. */
    nvr_t *nvr;

    /* DRAM banks 0-3 = the four nibbles of chipset registers 02h/03h (bank0
       = 02h[3:0], bank1 = 02h[7:4], bank2 = 03h[3:0], bank3 = 03h[7:4]).
       What is on each bank comes from real-hardware measurements
       (rampatch/NOTES.md), not from the schematic's pin names (those are
       guesses on the undocumented chipset):
         bank0 = the on-board 4 MiB (4 MB board: 02h=0Bh, 03h=00h)
         bank1 = nothing (the BIOS sizes 5Bh into it and the count stops)
         bank2, bank3 = the memory card (8 MB card: 03h=C0h; 32 MB card:
         03h=DDh; 24 MB card: 03h=DCh)
       The DRAM behind each bank is kept in ram[]: bank0 at 0, then bank2,
       then bank3. */
    pc110_dram_t dram[PC110_DRAM_SLICES];
    uint32_t     bank_size[4];  /* bytes of DRAM on bank 0..3 (0 = none) */
    uint32_t     bank_start[4]; /* where that DRAM is in ram[] */
    uint8_t      bank_cd[4], bank_rd[4]; /* the DRAM's column / row address bits */
    /* The card's RAM_ID0/RAM_ID1 pins (pulled up, 470k), read by PLUTO. */
    uint8_t card_id;
    /* A CompactFlash card in the CF slot (J11): its CD1#/CD2# pins are tied
       to ground on the card and go to PLUTO (IDE_CF_CD1#/CD2#). */
    uint8_t cf_card;
} pc110_t;

/* ---- SMRAM ---------------------------------------------------------------- */

/* 86Box's separate SMRAM (ram_base 30000h) keeps its own 64 KiB; in SMM it
   always shows, outside SMM only while port 302h bit 3 is set. */
static void
pc110_smram_update(pc110_t *dev)
{
    smram_enable(dev->smram, 0x00030000, 0x00030000, 0x10000, !!(dev->reg302 & 0x0008), 1);
    flushmmucache();
}

/* ---- DRAM decode (chipset registers 02h/03h) ---------------------------------
   Each bank nibble is a type code; the BIOS takes the bank size as
   2^((type & 7) - 1) MiB (0Bh = 4, 0Ch = 8, 0Dh/05h = 16, 0Ah = 2 MiB), and 0
   in the low three bits as no bank. The chipset stacks the banks from address
   0 in the order 0, 1, 2, 3 (measured: rampatch/NOTES.md). Inside a bank the
   address goes to the DRAM through its row/column organisation (below), so
   a bank programmed with the wrong organisation shows the DRAM wrapped the
   way the real chips do; a bank with no DRAM answers nothing (FFh here; the
   real board returns whatever was last on the data bus, EMPTYBK without a
   card: the last code bytes fetched, or the last data written).
   An access to bank1 (RAS1, not connected anywhere) stops the machine for
   good while the programmed banks add up to more than 32 MiB (the decode
   limit: a bank past it probably wraps onto low addresses). Real board,
   2026-11-18 (reg02/reg03, total programmed):
   - EMPTYBK, 32 MB card, 5B/DD (52 MiB): hangs on the first read at 4 MiB
   - original BIOS, 32 MB card, 5B/0D (36 MiB): stops in the POST memory
     count (1Eh) at the 4 MiB block (F000:5FC7), cursor blinking
   - EMPTYBK without a card, 5B/00 (20 MiB): no hang, the read floats
   - fixed BIOS sizing bank1 at 4 MiB, 5B/00 (20 MiB): no hang
   - original BIOS, the user's 24 MB card (a 32 MB card with one bank's
     DRAM A11 tied low), sizing bank1 at 12 MiB, 5B/0C (28 MiB): no hang
   This rule is the one that fits all five; the mechanism is not known. Nothing answers at or above 32 MiB: A25 is decoded and higher
   addresses do not wrap down (PROBE32 on the real board). 0-640 KiB goes
   through the decode too: the BIOS sizes bank0 at address 0. */
/* The type code is the bank's DRAM organisation: how many CPU address bits
   (above A1, i.e. 32-bit words) the chipset puts on MA as the column
   address, and how many as the row. Read from the original BIOS's sizing
   (F000:3889): with type 05h it looks for the bank wrapping at +1/+2/+4 KiB
   (the DRAM has 8/9/10 column bits -> 0Bh/0Ah/next step), then with 0Dh at
   +4/+8 MiB (10/11 row bits -> 03h/0Ch, else 0Dh). Sizes match its
   2^((t & 7) - 1) MiB. 05h's split is not observable with the DRAM on this
   board (only "11 or more column bits"): 11/11 is ASSUMED. */
static int
pc110_bank_org(uint8_t type, uint8_t *ct, uint8_t *rt)
{
    static const struct { uint8_t t, c, r; } org[] = {
        { 0x0b, 8, 12 }, { 0x0a, 9, 10 }, { 0x03, 10, 10 },
        { 0x0c, 10, 11 }, { 0x0d, 10, 12 }, { 0x05, 11, 11 },
    };
    int bits;

    if (!(type & 7))
        return 0;
    for (int i = 0; i < (int) (sizeof(org) / sizeof(org[0])); i++)
        if (org[i].t == type) {
            *ct = org[i].c;
            *rt = org[i].r;
            return 1;
        }
    /* not a code the BIOS uses: same size, 10 column bits (unknown split) */
    bits = 20 + (type & 7) - 1 - 2; /* log2(words) */
    *ct  = 10;
    *rt  = (uint8_t) (bits - 10);
    pc110_log("PC110: DRAM type %02X is not one the BIOS uses; assuming %u column bits\n", type, *ct);
    return 1;
}

/* CPU address in a bank -> offset in ram[]. The chipset splits the word
   address into column (low ct bits) and row (next rt bits); the DRAM only
   sees as many of each as it has (bank_cd/bank_rd). Column or row bits the
   chipset does not drive are taken as 0 (not measured). */
static inline uint32_t
pc110_dram_xlat(const pc110_t *dev, const pc110_dram_t *d, uint32_t addr)
{
    uint32_t off  = addr - d->bank_base;
    uint32_t word = off >> 2;
    uint32_t col  = word & ((1u << d->ct) - 1);
    uint32_t row  = (word >> d->ct) & ((1u << d->rt) - 1);
    uint8_t  cd   = dev->bank_cd[d->bank];

    col &= (1u << cd) - 1;
    row &= (1u << dev->bank_rd[d->bank]) - 1;
    return dev->bank_start[d->bank] + (((row << cd) | col) << 2) + (off & 3);
}

static void
pc110_dram_update(pc110_t *dev)
{
    uint32_t base = 0, bbase[4], bsize[4];
    uint8_t  ct[4] = { 0 }, rt[4] = { 0 };

    for (int b = 0; b < 4; b++) {
        uint8_t reg  = dev->eced[0x02 + (b >> 1)];
        uint8_t type = (b & 1) ? (reg >> 4) : (reg & 0x0f);

        bsize[b] = pc110_bank_org(type, &ct[b], &rt[b]) ? (1u << (ct[b] + rt[b] + 2)) : 0;
        bbase[b] = base;
        base += bsize[b];
    }

    for (int i = 0; i < PC110_DRAM_SLICES; i++) {
        pc110_dram_t *d   = &dev->dram[i];
        int           hit = -1;

        for (int b = 0; b < 4; b++)
            if (bsize[b] && (d->base >= bbase[b]) && (d->base < (bbase[b] + bsize[b])))
                hit = b;
        d->hang = 0;
        if ((hit == 1) && !dev->bank_size[1] && (base > (32u << 20))) {
            d->bank = 1;
            d->fast = 0;
            d->hang = 1;
            mem_mapping_set_exec(&d->mapping, NULL);
            mem_mapping_enable(&d->mapping);
            continue;
        }
        if ((hit < 0) || !dev->bank_size[hit]) {
            mem_mapping_disable(&d->mapping);
            continue;
        }
        d->bank      = (uint8_t) hit;
        d->bank_base = bbase[hit];
        d->ct        = ct[hit];
        d->rt        = rt[hit];
        /* same column split as the DRAM: the slice is plain, wrapped DRAM */
        d->fast = (ct[hit] == dev->bank_cd[hit]);
        if (d->fast) {
            d->phys = dev->bank_start[hit] + ((d->base - bbase[hit]) % dev->bank_size[hit]);
            mem_mapping_set_exec(&d->mapping, ram + d->phys);
        } else
            mem_mapping_set_exec(&d->mapping, NULL);
        mem_mapping_enable(&d->mapping);
    }
    flushmmucache();
    if (pc110_smmlog) {
        pc110_log("PC110: DRAM 02=%02X 03=%02X:", dev->eced[0x02], dev->eced[0x03]);
        for (int i = 0; i < PC110_DRAM_SLICES; i++) {
            const pc110_dram_t *d = &dev->dram[i];
            if (d->mapping.enable)
                pc110_log(" %u:b%u%s%X", i, d->bank, d->fast ? "@" : "~", d->fast ? (d->phys >> 20) : 0);
        }
        pc110_log("\n");
    }
}

/* an access to RAS1 with the card in: the CPU never sees the cycle end */
static void
pc110_dram_hang(const pc110_dram_t *d, uint32_t addr)
{
    pc110_t *dev = d->dev;

    if (!dev->bus_hung) {
        dev->bus_hung = 1;
        cpu_power_off = 1;
        pc110_log("PC110: access to bank1 (RAS1, no DRAM) at %08X with the banks past 32 MiB: machine stopped (%04X:%08X, 02=%02X 03=%02X)\n",
                  addr, CS, cpu_state.pc, dev->eced[0x02], dev->eced[0x03]);
    }
}

static uint8_t
pc110_dram_readb(uint32_t addr, void *priv)
{
    const pc110_dram_t *d = (pc110_dram_t *) priv;

    if (d->hang) {
        pc110_dram_hang(d, addr);
        return 0xff;
    }
    if (d->fast)
        return ram[d->phys + (addr & 0xfffff)];
    return ram[pc110_dram_xlat(d->dev, d, addr)];
}

static uint16_t
pc110_dram_readw(uint32_t addr, void *priv)
{
    const pc110_dram_t *d = (pc110_dram_t *) priv;

    if (d->hang) {
        pc110_dram_hang(d, addr);
        return 0xffff;
    }
    if (d->fast)
        return *(uint16_t *) &ram[d->phys + (addr & 0xfffff)];
    return pc110_dram_readb(addr, priv) | (pc110_dram_readb(addr + 1, priv) << 8);
}

static uint32_t
pc110_dram_readl(uint32_t addr, void *priv)
{
    const pc110_dram_t *d = (pc110_dram_t *) priv;

    if (d->hang) {
        pc110_dram_hang(d, addr);
        return 0xffffffff;
    }
    if (d->fast)
        return *(uint32_t *) &ram[d->phys + (addr & 0xfffff)];
    return pc110_dram_readw(addr, priv) | ((uint32_t) pc110_dram_readw(addr + 2, priv) << 16);
}

static void
pc110_dram_writeb(uint32_t addr, uint8_t val, void *priv)
{
    const pc110_dram_t *d = (pc110_dram_t *) priv;

    if (d->hang) {
        pc110_dram_hang(d, addr);
        return;
    }
    if (d->fast)
        ram[d->phys + (addr & 0xfffff)] = val;
    else
        ram[pc110_dram_xlat(d->dev, d, addr)] = val;
}

static void
pc110_dram_writew(uint32_t addr, uint16_t val, void *priv)
{
    const pc110_dram_t *d = (pc110_dram_t *) priv;

    if (d->hang) {
        pc110_dram_hang(d, addr);
        return;
    }
    if (d->fast)
        *(uint16_t *) &ram[d->phys + (addr & 0xfffff)] = val;
    else {
        pc110_dram_writeb(addr, val & 0xff, priv);
        pc110_dram_writeb(addr + 1, val >> 8, priv);
    }
}

static void
pc110_dram_writel(uint32_t addr, uint32_t val, void *priv)
{
    const pc110_dram_t *d = (pc110_dram_t *) priv;

    if (d->hang) {
        pc110_dram_hang(d, addr);
        return;
    }
    if (d->fast)
        *(uint32_t *) &ram[d->phys + (addr & 0xfffff)] = val;
    else {
        pc110_dram_writew(addr, val & 0xffff, priv);
        pc110_dram_writew(addr + 2, val >> 16, priv);
    }
}

/* Memory cards. 86Box's RAM size picks the card (on-board 4 MiB + card).
   Each bank is given as the DRAM's column/row address bits (0 = empty).
   Measured on the real board (rampatch/NOTES.md, original BIOS sizing where
   it works):
   - on board: bank0 type 0Bh = 8/12 (two HM51W16160, 1M x 16, 4K refresh)
   - no card: ID pins pulled up = 3
   - 8 MB card: bank3 0Ch = 10/11; ID 0 (Easy-Setup's table: 0 -> 8 MB)
   - 32 MB card: bank2 and bank3 0Dh = 10/12; ID0=0 ID1=1 = 2
   - 24 MB card: bank2 0Ch, bank3 0Dh (03h=DCh); its ID is NOT measured
   The 4 MB and 16 MB cards are not measured at all: ASSUMED below. */
static const struct {
    uint32_t    kb;           /* card size */
    uint8_t     id;           /* RAM_ID1:RAM_ID0 */
    uint8_t     c2, r2, c3, r3; /* bank2 / bank3 DRAM column and row bits */
    const char *note;
} pc110_cards[] = {
    {     0, 3,  0,  0,  0,  0, "no card" },
    {  4096, 1,  0,  0,  8, 12, "4 MB card (ID and DRAM ASSUMED, not measured)" },
    {  8192, 0,  0,  0, 10, 11, "8 MB card" },
    { 16384, 2,  0,  0, 10, 12, "16 MB card (ID and DRAM ASSUMED, not measured)" },
    { 24576, 2, 10, 11, 10, 12, "24 MB card (ID ASSUMED; DRAM measured)" },
    { 32768, 2, 10, 12, 10, 12, "32 MB card" },
};

static void
pc110_dram_init(pc110_t *dev)
{
    uint32_t card_kb = (mem_size > 4096) ? (mem_size - 4096) : 0;
    uint32_t start   = 0;
    int      c       = 0;

    for (int i = 0; i < (int) (sizeof(pc110_cards) / sizeof(pc110_cards[0])); i++)
        if (pc110_cards[i].kb <= card_kb)
            c = i;
    if (pc110_cards[c].kb != card_kb)
        pc110_log("PC110: %u KB of RAM is not on-board 4 MB + a known card; using %s\n", mem_size,
                  pc110_cards[c].note);

    dev->card_id    = pc110_cards[c].id;
    dev->bank_cd[0] = 8;
    dev->bank_rd[0] = 12;
    dev->bank_cd[1] = dev->bank_rd[1] = 0;
    dev->bank_cd[2] = pc110_cards[c].c2;
    dev->bank_rd[2] = pc110_cards[c].r2;
    dev->bank_cd[3] = pc110_cards[c].c3;
    dev->bank_rd[3] = pc110_cards[c].r3;
    for (int b = 0; b < 4; b++) {
        dev->bank_size[b]  = dev->bank_cd[b] ? (1u << (dev->bank_cd[b] + dev->bank_rd[b] + 2)) : 0;
        dev->bank_start[b] = start;
        start += dev->bank_size[b];
    }

    /* replace 86Box's flat RAM (0-640 KiB and above 1 MiB) by the bank decode */
    mem_mapping_disable(&ram_low_mapping);
    mem_mapping_disable(&ram_high_mapping);
    /* 86Box marks addresses past its RAM size as external, which hides
       internal mappings; the chipset decodes DRAM up to 32 MiB whatever is
       installed (a bank can be programmed past the real DRAM) */
    mem_set_mem_state_both(0x100000, (PC110_DRAM_SLICES - 1) << 20, MEM_READ_INTERNAL | MEM_WRITE_INTERNAL);
    for (int i = 0; i < PC110_DRAM_SLICES; i++) {
        pc110_dram_t *d = &dev->dram[i];

        d->dev  = dev;
        d->base = (uint32_t) i << 20;
        d->phys = 0;
        mem_mapping_add(&d->mapping, d->base, i ? 0x100000 : 0xa0000,
                        pc110_dram_readb, pc110_dram_readw, pc110_dram_readl,
                        pc110_dram_writeb, pc110_dram_writew, pc110_dram_writel,
                        NULL, MEM_MAPPING_INTERNAL, d);
        mem_mapping_disable(&d->mapping);
    }
}

/* ---- chipset registers ECh/EDh: which bits exist ------------------------------
   From the real board (rampatch: CHIPDUMP.TXT, PROBE32.TXT):
   - implemented indexes are 00-23h, 2C-3Fh and 70-74h; the others read FFh
   - the bits PROBE32 could flip (r = w) are writable; the rest keep their
     value (read-only or pin straps). Indexes PROBE32 did not try (01-09h,
     0D-18h, 20-23h: the BIOS init table and the 480-style shadow/cache
     registers) are taken as fully writable, except 04h (bits 7-5 fixed)
   - sticky: 0Ah bit 5 and 0Ch bit 6 stay 1 until reset once written 1 */
static int
pc110_eced_present(uint8_t i)
{
    return (i <= 0x23) || ((i >= 0x2c) && (i <= 0x3f)) || ((i >= 0x70) && (i <= 0x74));
}

static uint8_t
pc110_eced_wmask(uint8_t i)
{
    switch (i) {
        case 0x00: return 0x00; /* chip ID 42h */
        case 0x04: return 0x1f;
        case 0x0a: return 0x00; /* bit 5: sticky, handled apart */
        case 0x19: case 0x1a: case 0x1b: case 0x1e: case 0x1f:
        case 0x2c: case 0x2d: case 0x2e: case 0x2f: case 0x32: case 0x33: case 0x3f:
            return 0x00;
        case 0x1c: return 0xfd;
        case 0x30: case 0x34: return 0xfe;
        case 0x31: case 0x35: return 0xfb;
        case 0x36: return 0x80;
        case 0x37: return 0x10;
        case 0x3a: return 0xc0;
        case 0x3c: return 0xfc;
        case 0x3d: return 0x03;
        case 0x70: return 0xe3;
        default:   return 0xff;
    }
}

static void
pc110_eced_write(pc110_t *dev, uint8_t i, uint8_t val)
{
    uint8_t m = pc110_eced_wmask(i);

    if (!pc110_eced_present(i))
        return;
    uint8_t sticky = (i == 0x0a) ? 0x20 : ((i == 0x0c) ? 0x40 : 0x00);

    dev->eced[i] = (dev->eced[i] & ~m) | (val & m) | (dev->eced[i] & sticky) | (val & sticky);
}

/* ---- BIOS flash (E28F002BX-T) -------------------------------------------------
   Command set from the Intel datasheet (flasher/E28F002BX-T80.pdf), as the
   flasher session modelled it (flasher/xflash/test_emu.py): FFh read array,
   90h identifier (89h, 7Ch), 70h read status, 50h clear status, 40h/10h
   program (the next write ANDs a byte in), 20h + D0h erase a block. Program
   and erase need VPP (port 98h bit 3) and finish at once (status 80h).
   Blocks: 128K main, 96K main, two 8K parameter, 16K boot. */
#define PC110_FLASH_ARRAY 0
#define PC110_FLASH_ID    1
#define PC110_FLASH_SR    2
#define PC110_FLASH_PROG  3
#define PC110_FLASH_ERASE 4

static void pc110_update_decode(pc110_t *dev);
static void pc110_flash_save(const uint8_t *array);

/* flash address for a CPU address on the slot bus (E0000-FFFFF window, or
   its top-of-memory alias): A16-A0 from the bus, A17 = NOT port 98h bit 2 */
static inline uint32_t
pc110_flash_addr(const pc110_t *dev, uint32_t addr)
{
    return ((dev->planar_control & 0x04) ? 0x00000 : 0x20000) | (addr & 0x1ffff);
}

static uint8_t
pc110_flash_read(pc110_t *dev, uint32_t fa)
{
    switch (dev->flash_state) {
        case PC110_FLASH_ID:
            return (fa & 1) ? 0x7c : 0x89;
        case PC110_FLASH_SR:
        case PC110_FLASH_PROG:
        case PC110_FLASH_ERASE:
            return dev->flash_sr;
        default:
            return dev->upper[fa];
    }
}

static void
pc110_flash_write(pc110_t *dev, uint32_t fa, uint8_t val)
{
    static const uint32_t blocks[][2] = {
        { 0x00000, 0x20000 }, { 0x20000, 0x18000 }, { 0x38000, 0x2000 },
        { 0x3a000, 0x2000 }, { 0x3c000, 0x4000 }
    };
    int vpp = !!(dev->planar_control & 0x08);
    uint8_t old = dev->flash_state;

    /* WE#: only while PLUTO enables it and the POST write lock is off */
    if (!(dev->planar_control & 0x08) || (dev->planar_control & 0x03))
        return;

    switch (dev->flash_state) {
        case PC110_FLASH_PROG:
            if (vpp) {
                dev->upper[fa] &= val;
                dev->flash_dirty = 1;
            } else
                dev->flash_sr |= 0x18; /* program error, VPP low */
            dev->flash_state = PC110_FLASH_SR;
            break;
        case PC110_FLASH_ERASE:
            if (val != 0xd0)
                dev->flash_sr |= 0x30; /* command sequence error */
            else if (!vpp)
                dev->flash_sr |= 0x28; /* erase error, VPP low */
            else
                for (int b = 0; b < 5; b++)
                    if ((fa >= blocks[b][0]) && (fa < (blocks[b][0] + blocks[b][1]))) {
                        memset(&dev->upper[blocks[b][0]], 0xff, blocks[b][1]);
                        dev->flash_dirty = 1;
                    }
            dev->flash_state = PC110_FLASH_SR;
            break;
        default:
            switch (val) {
                case 0xff: dev->flash_state = PC110_FLASH_ARRAY; break;
                case 0x90: dev->flash_state = PC110_FLASH_ID;    break;
                case 0x70: dev->flash_state = PC110_FLASH_SR;    break;
                case 0x50: dev->flash_sr = 0x80;                 break;
                case 0x20: dev->flash_state = PC110_FLASH_ERASE; break;
                case 0x40:
                case 0x10: dev->flash_state = PC110_FLASH_PROG;  break;
                default:
                    pc110_log("PC110: flash: unknown command %02X at %05X\n", val, fa);
                    break;
            }
            break;
    }
    if ((old == PC110_FLASH_ARRAY) != (dev->flash_state == PC110_FLASH_ARRAY))
        pc110_update_decode(dev); /* the fast path reads the array */
}

/* ROMCS# for a slot bus read: ROMSET (0Ch) ROMMOV[2:0] = bits 6-4,
   VL82C486 data sheet Table 9 "Relocation of System and Slot ROM" (p.30;
   the VL82C480 one has the same ROMSET register):
              000   001   010   011   100   101   110   111
     E0000    ROM   slot  slot  slot  ROM   slot  slot  slot
     C0000    slot  slot  ROM   ROM   slot  slot  ROM   ROM   (C0000-C7FFF)
     C8000    slot  slot  slot  ROM   slot  slot  slot  ROM   (C8000-CFFFF)
     F0000    ROM always; D0000 never.
   The BIOS leaves 0Ch = 29h (010) after POST: the E segment is then empty
   (the real board's E000h EMM386 page frame, 39H5729.img) and C0000-C7FFF
   is the flash, where the flash's own address bits put the video BIOS. */
static int
pc110_romcs(const pc110_t *dev, uint32_t addr)
{
    uint8_t mov = (dev->eced[0x0c] >> 4) & 7;

    if (addr >= 0xf0000)
        return 1;
    if (addr >= 0xe0000)
        return (mov & 3) == 0;
    if (addr >= 0xd0000)
        return 0;
    if (addr >= 0xc8000)
        return (mov & 3) == 3;
    return (mov & 2) != 0;
}

/* ---- slot bus at C0000-FFFFF -------------------------------------------------
   What answers when the chipset sends a C/D/E/F block to the slot bus (shadow
   registers 0Fh-12h, below): the flash in E0000-FFFFF; nothing (FFh) in
   C0000-DFFFF (the 65535 has no ROM; real board: CC000-CFFFF and D0000-DFFFF
   read FFh). The font ROM window (BOWMAN) is a mapping of its own on top. */
static uint8_t
pc110_upper_read(uint32_t addr, void *priv)
{
    pc110_seg_t *s = (pc110_seg_t *) priv;

    if (!pc110_romcs(s->dev, addr))
        return 0xff;
    return pc110_flash_read(s->dev, pc110_flash_addr(s->dev, addr));
}

static uint16_t
pc110_upper_readw(uint32_t addr, void *priv)
{
    return pc110_upper_read(addr, priv) | (pc110_upper_read(addr + 1, priv) << 8);
}

static uint32_t
pc110_upper_readl(uint32_t addr, void *priv)
{
    return pc110_upper_readw(addr, priv) | (pc110_upper_readw(addr + 2, priv) << 16);
}

static void
pc110_upper_write(uint32_t addr, uint8_t val, void *priv)
{
    pc110_seg_t *s = (pc110_seg_t *) priv;

    if (s->base >= 0xe0000)
        pc110_flash_write(s->dev, pc110_flash_addr(s->dev, addr), val);
}

static void
pc110_upper_writew(uint32_t addr, uint16_t val, void *priv)
{
    pc110_upper_write(addr, val & 0xff, priv);
    pc110_upper_write(addr + 1, val >> 8, priv);
}

static void
pc110_upper_writel(uint32_t addr, uint32_t val, void *priv)
{
    pc110_upper_writew(addr, val & 0xffff, priv);
    pc110_upper_writew(addr + 2, val >> 16, priv);
}

/* the ROM at the top of the address space (CPU A31 = 1: the reset vector) */
static uint8_t
pc110_flash_high_read(uint32_t addr, void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    return pc110_flash_read(dev, pc110_flash_addr(dev, addr));
}

static void
pc110_flash_high_write(uint32_t addr, uint8_t val, void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    pc110_flash_write(dev, pc110_flash_addr(dev, addr), val);
}

static void
pc110_update_decode(pc110_t *dev)
{
    /* fast path for E/F while the flash reads its array */
    for (int i = 2; i < 4; i++) {
        pc110_seg_t *s = &dev->seg[i];

        if ((dev->flash_state == PC110_FLASH_ARRAY) && pc110_romcs(dev, s->base))
            mem_mapping_set_exec(&s->mapping, &dev->upper[pc110_flash_addr(dev, s->base)]);
        else
            mem_mapping_set_exec(&s->mapping, NULL);
    }
    if (dev->flash_state == PC110_FLASH_ARRAY)
        mem_mapping_set_exec(&dev->flash_high, &dev->upper[pc110_flash_addr(dev, 0)]);
    else
        mem_mapping_set_exec(&dev->flash_high, NULL);
    flushmmucache();
}

/* ---- shadow control: chipset registers 0Dh-12h ---------------------------------
   As the VL82C480's AAXS-FAXS (datasheet p.21), which the real board follows
   (bios_addmenu/MEMORY_MAP.md): 0Dh-12h = the A/B/C/D/E/F segments, two bits
   per 16 KiB block (bits 1-0 = X0000h ... 7-6 = XC000h): 00 = read/write the
   slot bus, 01 = read slot / write RAM, 10 = read RAM / write slot, 11 = RAM.
   RAM is the DRAM under A0000-FFFFF (86Box's ram_mid mapping); the slot bus is
   the VGA (A/B), nothing (C/D) and the flash (E/F). Registers 13h-18h (cache
   / write protect) have no effect: there is no cache controller (19h reads
   back 1Ah whatever is written). */
static void
pc110_shadow_update(pc110_t *dev)
{
    for (int seg = 0; seg < 6; seg++) {
        uint8_t reg = dev->eced[0x0d + seg];

        for (int blk = 0; blk < 4; blk++) {
            uint8_t  m    = (reg >> (blk * 2)) & 3;
            uint32_t base = 0xa0000 + (seg << 16) + (blk << 14);

            mem_set_mem_state_both(base, 0x4000,
                                   ((m & 2) ? MEM_READ_INTERNAL : MEM_READ_EXTANY) |
                                   ((m & 1) ? MEM_WRITE_INTERNAL : MEM_WRITE_EXTANY));
        }
    }
    flushmmucache();
}

/* ---- font ROM window -----------------------------------------------------
   U36, MSM538032C 8 Mbit mask ROM (IBM 84G7940, 03/23/95: font.BIN, kept as
   roms/machines/ibmpc110/pc110_font.bin), 16-bit data on the ISA bus; ISA
   A0-A12 give the 8 KB window offset and BOWMAN drives the upper address
   lines (FONTROM_A12-19) and FONTROM_CE# (schematic sheets 10 and 12).
   - 1160h: bank = ROM address bits 19-13; bit 7 reads back but is not an
     address (real board, FONTCHK: bank 80h = 00h, FFh = 7Fh)
   - 1162h: window segment bits 15-9 (bit 0 reads 0: DFh -> DEh)
   - 1163h: bit 0 = window on (the other bits read 0)
   POST (F000:4094) turns the window off, looks for an 8 KB block of FFh
   from C000h + (CMOS 4Dh bits 3-0) x 200h up to DFFFh, puts the window
   there and turns it on (DE000h on the real board: REGDUMP 1160=00
   1162=DE 1163=01, 1161 reads FFh). The SMM saves and restores the three
   ports over a suspend (3800:4803/4823). The ROM starts with an 8 KB option
   ROM header ("55 AA 10 CB", entry = RETF) and "FONT"; DOS/V reads the
   glyphs through the window. */

static uint8_t
pc110_font_read(uint32_t addr, void *priv)
{
    pc110_t *dev = (pc110_t *) priv;
    return dev->font[((dev->font_bank & 0x7f) << 13) | (addr & 0x1fff)];
}

static void
pc110_font_update(pc110_t *dev)
{
    if (!dev->font)
        return;
    if (dev->font_enable) {
        mem_mapping_set_addr(&dev->font_mapping, (uint32_t) (dev->font_segment & 0xfe) << 12, 0x2000);
        mem_mapping_enable(&dev->font_mapping);
    } else
        mem_mapping_disable(&dev->font_mapping);
}

/* ---- I/O ------------------------------------------------------------------ */

static void
pc110_unlock_track(pc110_t *dev, uint16_t port)
{
    /* VL82C420 "block 2" unlock: reads of FC23h, F023h, C023h, 23h. */
    switch (dev->unlock_step) {
        case 0:
            dev->unlock_step = (port == 0xfc23) ? 1 : 0;
            break;
        case 1:
            dev->unlock_step = (port == 0xf023) ? 2 : ((port == 0xfc23) ? 1 : 0);
            break;
        case 2:
            dev->unlock_step = (port == 0xc023) ? 3 : 0;
            break;
        default:
            dev->unlock_step = 0;
            if (port == 0x0023)
                dev->block2_gate = 1;
            break;
    }
}

/* ---- RB5C396 (82365SL compatible) PC Card controller at 3E0h/3E1h ----
   Two slots: index 00h-3Fh and 40h-7Fh. Only the card status change (CSC)
   interrupt is modelled beyond plain registers; no card is inserted. */
static uint8_t
pcic_reg(uint8_t index)
{
    /* the global control register (1Eh) is shared by both slots */
    return ((index & 0x3f) == 0x1e) ? 0x1e : index;
}

static void
pcic_update_irq(pc110_t *dev, uint8_t sock)
{
    uint8_t cfg  = dev->pcic[sock | 0x05];
    int     irq  = cfg >> 4;
    int     want = (dev->pcic[sock | 0x04] & cfg & 0x0f) != 0;
    int     slot = (sock >> 6) & 1;

    /* steerable lines: IRQ3, 4, 5, 7, 9, 10, 11, 12, 14, 15 */
    if (!((1 << irq) & 0xdeb8))
        irq = 0;
    if (dev->pcic_irq[slot] && (!want || (dev->pcic_irq[slot] != irq))) {
        picintc(1 << dev->pcic_irq[slot]);
        dev->pcic_irq[slot] = 0;
    }
    if (want && irq && !dev->pcic_irq[slot]) {
        picint(1 << irq);
        dev->pcic_irq[slot] = irq;
    }
}

static struct pc110_t *pc110_dev;
extern int  pc110_pmcu_io2(void);  /* m_at_pc110_mcu.c: PMCU P14 */
extern void pc110_pmcu_int1(void); /* m_at_pc110_mcu.c: PMCU INT1 request */

/* ---- the MemoPad port (BOWMAN, "Inking") ------------------------------------
   The power MCU reads the pad (its A/D) and hands the pen packets to BOWMAN
   over its P0 bus; BOWMAN shows them to the host. From the DOS driver
   INKDRV.COM (RIOS Systems 1995, on the recovery floppy 39H5729 in
   PTP110.LZH) and power.BIN:
   - Port and IRQ: BOWMAN 23h bit 7 = on, bits 3-0 = the IRQ; 24h/25h = the
     port (15E0h, 25E0h or 35E0h), all set by the SMM (3800:6164) from the
     virtual register 96h, which the driver also reads (bits 1-0 port, bits
     6-4 IRQ 3/4/10/11/12/15/5/7, bit 7 on).
   - base+0: the byte the PMCU put on P0 when it raised P15 (IO1) (DC6Fh).
     Reading it here also ends the IRQ request (edge-triggered ISA line).
   - base+1 bit 7: the inverse of the PMCU's P14 (IO2), which it drives high
     while the pad is on (CE1Ah ... CE20h) and low when off. The driver turns
     the pad off with 30h and then waits for bit 7 = 1 (016Fh). Other bits
     read 1 (not known).
   - base+2: control. Bit 3 goes, inverted, to the PMCU's P41 (IO4, active
     low): the pad is on while it is 1 (CDDDh; the driver writes 38h to
     start, 30h to stop, 04h at install). Bit 0 going 1 -> 0 is IO3 to the PMCU's INT1, "next byte"
     (the driver pulses it after each byte, 0229h; INT1 is falling-edge,
     INTEDGE = 09h, handler DC61h). Bits 5-4 and 2: not known, kept. */
static uint16_t
pc110_ink_base(pc110_t *dev)
{
    return (uint16_t) ((dev->eca[0x24] << 8) | (dev->eca[0x25] & 0xf8));
}

static uint8_t
pc110_ink_read(pc110_t *dev, uint16_t port)
{
    if ((port & 0xfff8) != pc110_ink_base(dev))
        return 0xff;
    switch (port & 7) {
        case 0:
            if (dev->ink_irq) {
                picintc(1 << dev->ink_irq);
                dev->ink_irq = 0;
            }
            return dev->ink_data;
        case 1:
            return pc110_pmcu_io2() ? 0x7f : 0xff;
        default:
            return dev->ink_control;
    }
}

static void
pc110_ink_write(pc110_t *dev, uint16_t port, uint8_t val)
{
    uint8_t old;

    if (((port & 0xfff8) != pc110_ink_base(dev)) || ((port & 7) != 2))
        return;
    old              = dev->ink_control;
    dev->ink_control = val;
    if ((old & 0x01) && !(val & 0x01))
        pc110_pmcu_int1();
}

/* the PMCU raised P15 (IO1) with a byte on P0 (m_at_pc110_mcu.c) */
void
pc110_ink_strobe(uint8_t val)
{
    pc110_t *dev = pc110_dev;
    int      irq;

    if (!dev)
        return;
    dev->ink_data = val;
    irq           = dev->eca[0x23] & 0x0f;
    if ((dev->eca[0x23] & 0x80) && irq) {
        if (dev->ink_irq)
            picintc(1 << dev->ink_irq);
        picint(1 << irq);
        dev->ink_irq = irq;
    }
}

/* BOWMAN IO4 -> PMCU P41: the pad on (m_at_pc110_mcu.c) */
int
pc110_ink_enabled(void)
{
    return pc110_dev ? !!(pc110_dev->ink_control & 0x08) : 0;
}

/* ---- Software SMI port --------------------------------------------------------
   Block 2 84h/85h hold the address of the software SMI port and B5h bit 2
   enables it, as on the 486SL/82360SL (ThinkPad 750 BIOS 91G1719: POST sets
   B5h bit 2, reads 84h/85h into DX and writes AX=0100h there to enter SMM).
   The PC110 SMM init (3800:2456) loads 84h/85h from CMOS FEh/FFh (15EEh on
   the real board) and then sets B5h bit 2 (3800:2472). A write to the port
   while B5h bit 2 is clear (early POST, before the handler is installed)
   does nothing. Reads: 80h, 00h as at 15EEh/15EFh on the real board. */
static uint8_t
pc110_smi_port_read(uint16_t port, void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    return (port == dev->smi_port) ? 0x80 : 0x00;
}

static void pc110_pm_smi(pc110_t *dev, uint8_t src);

/* SMOUT_CNTRL (block 2 FEh): bit n drives the 82360SL's SMOUTn pin, 1 =
   that peripheral's power off. On the PC110 bit 3 switches +5V_FDD, the
   supply of the dock's floppy drive (the controller itself stays on): the
   SMM cuts it when the drive's device timer runs out (FEh 37h -> 3Fh on the
   real board after 7.5 s) and puts it back from the I/O trap on 3F2h, then
   restarts the trapped OUT (SMRAM FF00h = FFh, 3800:3610). Bit 5 is taken
   by the SMM as the PC Card power; with no cards emulated it has nothing to
   switch yet. At power on all six outputs are set (3Fh): the POST only
   does FEh = (FEh AND F7h) OR 21h (F000:36AB), and the real board then
   reads 37h, so bits 1, 2 and 4 stay as the chip resets them; bits 6-7
   read 0. Bits 0, 3 and 5 are not seen before the POST writes them. */
static void
pc110_smout(pc110_t *dev)
{
    fdd_set_power(&drives[0], !(dev->block2[0xfe] & 0x08));
}

/* Bus time of every I/O access (from pc110_io_trace(); io.c then charges no
   io_delay). Measured on the real board with IOTIME (a LOOP around one
   instruction, 2026-12-08), beyond what the CPU takes for the IN itself:
   - byte I/O to the AT-bus side - 61h, 64h, 21h, 80h, 15ECh, 3E0h, OUT 84h
     and also byte 22h - all 1.77 us a loop against 0.25 us for a memory
     read: ISA_CYCLES(12) (1.44 us) on top of the instruction here;
   - 3DAh (the F65535, on the local bus): 0.57 us, ISA_CYCLES(2);
   - word 22h (CPUPWRMODE, inside the 486SL): 0.48 us, ISA_CYCLES(1); the
     IBU (700h-70Fh) is inside the CPU too and is taken the same way.
   An 8-bit device takes a word as two cycles (the IDE data ports are 16-bit).
   With the CPU clock divided (CPUPWRMODE bits 6-5, pc110_cpu_speed()), the
   real board's loops (SPDTEST/RFCOST, 2026-12-09; Fast/Medium/Slow):
   MOV AL,AH and memory 0.246/0.489/0.976 us, word 22h 0.727/1.452/2.901 us
   (all CPU clocks), IN 61h 2.016/2.782/4.351 us = about 0.77 us of CPU
   clocks + 1.25 us fixed. So an AT-bus cycle is 6 CPU clocks (synchronising
   to the bus) plus fixed time; the CPU-internal ports are all CPU clocks;
   the local bus (F65535) is not measured and is kept fixed. */
#define PC110_ISA_CPU_CLKS 6
static void
pc110_bus_time(int size, uint16_t port)
{
    int32_t t;
    int     n = size;

    if ((port >= 0x03b0) && (port <= 0x03df)) {
        cycles -= ISA_CYCLES(2);
        cpu_bus_fixed_cycles += ISA_CYCLES(2);
        return;
    }
    if (((port == 0x0022) && (size >= 2)) || ((port & 0xfff0) == 0x0700)) {
        cycles -= ISA_CYCLES(1); /* CPU clocks */
        return;
    }
    if ((size >= 2) && ((port == 0x01f0) || (port == 0x0170)))
        n = size >> 1;
    t = ISA_CYCLES(12);
    cycles -= t * n;
    if (t > PC110_ISA_CPU_CLKS)
        cpu_bus_fixed_cycles += (t - PC110_ISA_CPU_CLKS) * n;
}

/* CPUPWRMODE bits 6-5: the CPU clock divided by 1, 2, 4 (8). The SMM puts
   the PS2 SPEED setting there (3800:5EFD, from virtual register 91h):
   Fast 00h, Medium 20h, Slow 40h; the real board runs 1/2 and 1/4 as fast
   (SPDTEST). 3 (1/8) is not seen from the BIOS. */
static void
pc110_cpu_speed(const pc110_t *dev)
{
    cpu_clk_div = 1 << ((dev->cfg22 >> 5) & 0x03);
}

static void
pc110_smi_port_write(uint16_t port, uint8_t val, void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    if (port != dev->smi_port)
        return;
    /* Software SMI (AX=5380h, BX=function): the BIOS SMI handler, installed
       at SMBASE 30000h + 8000h, does the work. */
    if (pc110_smmlog || pc110_smilog) {
        pc110_log("PC110: SMI request BX=%04X CX=%04X DX=%04X from %04X:%04X AX=%04X SI=%04X DI=%04X BP=%04X ES=%04X DS=%04X B5=%02X\n", BX, CX, DX, CS, cpu_state.pc, AX, SI, DI, BP, ES, DS, dev->block2[0xb5]);
    }
    /* SMI source status (block 2, B7h) bit 5 = software SMI (ASMI, enabled
       by B5h bit 2); the handler for that source reads the saved EAX
       (5380h) and dispatches on BX. */
    pc110_pm_smi(dev, 0x20);
}

static void
pc110_smi_port_map(pc110_t *dev)
{
    uint16_t port = dev->block2[0x84] | (dev->block2[0x85] << 8);

    if (port == dev->smi_port)
        return;
    if (dev->smi_port)
        io_removehandler(dev->smi_port, 0x0002, pc110_smi_port_read, NULL, NULL, pc110_smi_port_write, NULL, NULL, dev);
    dev->smi_port = port;
    if (port)
        io_sethandler(port, 0x0002, pc110_smi_port_read, NULL, NULL, pc110_smi_port_write, NULL, NULL, dev);
}

/* ---- audio: ES488 (U4) + YM3812 (U10), schematic sheets 21-22 ----------------
   The ES488 decodes its own address (220h: the BIOS resets the DSP at 226h,
   3800:4AA5) and selects the OPL (OPLCSB). Its IRQ and DRQ/DACK# go through
   BOWMAN (ESS_IRQ pin 51, ESS_DRQ 82, ESS_DACK# 86), which puts them on the
   ISA lines the SMM sets from virtual register 95h (3800:60EF): BOWMAN 20h
   bit 7 = routed, bits 6-4 = the DMA channel (1 or 3); 21h bits 3-0 = the
   IRQ number (3, 4, 10, 11, 12, 15, 5 or 7). PLUTO drives the chip's AEN
   (ESS_AEN, pin 54): the SMM's device power (3800:4A4C) sets PLUTO 02h bit 3
   after DSP command FDh to switch the audio off and clears it, then resets
   the DSP, to switch it on; with AEN high the chip sees no I/O. ESS_RESET
   and OPL_RESET come from the power good (sheet 21, U5C). */
static void *
pc110_ess(void)
{
    return device_get_priv(&ess_488_device);
}

static void
pc110_audio_route(pc110_t *dev)
{
    sb_t *ess = (sb_t *) pc110_ess();

    if (!ess)
        return;
    if (dev->eca[0x20] & 0x80) {
        sb_dsp_setirq(&ess->dsp, dev->eca[0x21] & 0x0f);
        sb_dsp_setdma8(&ess->dsp, (dev->eca[0x20] >> 4) & 0x07);
    } else
        sb_dsp_setirq(&ess->dsp, 0); /* not routed */
    ess_x488_set_bus(ess, !(dev->ecb[0x02] & 0x08));
}

/* The volume: BOWMAN's VOLUP/VOLDN (pins 91/92) pulse the DS1669S-50 (U48)
   UC/DC inputs. The pot sits between the mixer (U47B: ES488, OPL, modem,
   PC speaker) and the headphone and speaker amplifiers, RH = the mix, RL =
   ground, RW = out: the output is position/63 of the mix. BOWMAN 22h: write
   bit 7 = up (VOLUP) / down, bits 5-0 = the number of pulses; read = the last
   value written. To set a level the SMM first sends 63 down pulses
   (3800:1FC2), then up to the position of the level 0-7 (CMOS 73h high
   nibble; 0, 2, 6, 12, 22, 29, 34, 39, table 3800:2083). Real board
   (REGDUMP): 22h = 96h, up 22 = level 4. The SMM (3800:208B) waits for 22h
   bit 6 to clear before each write, but on the real board (VOLTIME) bit 6
   never reads 1, not even right after writing 32 pulses: the pulses take no
   time the CPU can see, so the position moves at once here. */
static double pc110_vol_gain_now = 22.0 / 63.0;

/* The levels into the pot (sheets 21-22), with 86Box's full scale taken as
   the headphone amplifier's full swing: U47A runs on +5V_AUDIO alone,
   biased at 2.5 V, so +-2.5 V, after its gain of 2 (1 + R227/R220,
   10k/10k). The mixer U47B is an inverting summer with R25 = 1k.
   - ES488: AOUT swings 0.5 V to VDDA - 1.0 V at full scale (ES688 data
     sheet; VDDA = 5 V), +-1.75 V, through R34 = 1k: x1. With the wave
     volume (DFh) at 0Fh: 1.75 * 2 / 2.5 = 1.4.
   - YM3812: the YM3014B-F DAC swings +-VDD/4 at full scale (AVCC_OPL =
     +5V_SW_SWITCHED through R256 = 100R), +-1.25 V, buffered by U11B (x1)
     and summed through R26 = 2.2k: x0.4545. 1.25 * (1k / 2.2k) * 2 / 2.5
     for the full 16-bit data the YM3812 sends the DAC; 86Box's OPL2
     cores (nuked and ymfm alike) hand over that data halved, hence the
     extra 2.
   So the ES488 at full scale is 9.8 dB above the OPL at full scale. The
   speaker amplifier (LM4861, 2 * R121/R24 = 42.6) is not modelled: it
   takes the same signal far past its rails. */
#define PC110_ESS_LEVEL (1.75 * 2.0 / 2.5)
#define PC110_OPL_LEVEL (1.25 * (1.0 / 2.2) * 2.0 / 2.5 * 2.0)

double
pc110_audio_gain(void)
{
    return pc110_vol_gain_now;
}

static void
pc110_vol_apply(pc110_t *dev)
{
    /* the mixer, the pot's output stage and the speaker amplifier run on
       +5V_AUDIO / +5V_SW_SWITCHED (sheet 22), off in suspend and power off */
    dev->vol_gain = (dev->suspended || dev->powered_off) ? 0.0 : (dev->vol_pos / 63.0);
    pc110_vol_gain_now = dev->vol_gain;
    ess_x488_set_gain(pc110_ess(), dev->vol_gain);
}

static void
pc110_vol_write(pc110_t *dev, uint8_t val)
{
    int pos = dev->vol_pos + ((val & 0x80) ? (val & 0x3f) : -(val & 0x3f));

    dev->eca[0x22] = val;
    dev->vol_pos   = (pos < 0) ? 0 : ((pos > 63) ? 63 : pos);
    pc110_vol_apply(dev);
    if (val & 0x3f)
        pc110_log("PC110: volume at %i/63\n", dev->vol_pos);
}

/* the PC speaker goes through the same mixer and pot */
static void
pc110_vol_filter_spk(UNUSED(int channel), double *buffer, void *priv)
{
    const pc110_t *dev = (const pc110_t *) priv;

    *buffer *= dev->vol_gain;
}

static uint8_t
pc110_read(uint16_t port, void *priv)
{
    pc110_t *dev = (pc110_t *) priv;
    uint8_t  ret = 0xff;

    switch (port) {
        case 0x0022:
            /* bit 0 = CPUPWRMODE unlocked (read-only), bit 7 is the unlock
               key and is not kept: the real board reads 0108h locked and
               000Bh after the SMM's unlock and IBU open (FILODUMP) */
            ret = (dev->cfg22 & 0x7e) | dev->pwr_unlock;
            break;
        case 0x0023:
            ret = dev->cfg23;
            break;
        case 0x0025:
            /* Reads do not need the unlock gate: the SMI dispatcher (3800:5B4Bh)
               re-reads the status register B7h after closing it, and an FFh there
               would mean "every SMI source pending" forever. */
            ret = dev->block2[dev->block2_index];
            /* BDh, F9h and FAh are written by the SMI dispatcher on the way
               out (3800:5BB7-5BC5) and read FFh on the real board */
            if ((dev->block2_index == 0xbd) || (dev->block2_index == 0xf9) || (dev->block2_index == 0xfa))
                ret = 0xff;
            /* B8h holds the causes for the status SMI (B7h bit 1); the real
               board's WATCH never saw the lid cause, which the SMM handler
               reads at once (3800:50E3): taken as cleared by the read */
            /* reading FDh stops the CPU (standby, 3800:1558, followed by
               NOPs) until a wake-up IRQ (pc110_irq_hook) */
            if ((dev->block2_index == 0xfd) && in_smm) {
                dev->standby  = 1;
                cpu_power_off = 1;
                if (pc110_smmlog)
                    pc110_log("PC110: standby (block 2 FDh read)\n");
            }
            if ((dev->block2_index == 0xb8) && in_smm)
                dev->block2[0xb8] = 0x00;
            break;
        case 0x0076:
            /* Second NVRAM bank (battery backed, no lock: the SMM handler
               and the Easy-Setup system board test use it directly). */
            if (dev->nvr)
                ret = dev->nvr->regs[0x80 | dev->scamp_index];
            break;
        case 0x0094:
            ret = dev->planar_setup;
            break;
        case 0x0098:
            ret = dev->planar_control;
            break;
        case 0x0302:
        case 0x0303:
            /* write-only: the real board reads FFh FFh, so the BIOS's
               read-modify-writes (F000:33C4 "OR AX,8") store FFFFh/FFF7h */
            ret = 0xff;
            break;
        case 0x00ec:
            ret = dev->eced_index;
            break;
        case 0x00ed:
            /* Not gated by F9h/FBh: the Easy-Setup loader (F000:DDE6h, run
               from 3000:0) and the SMM handler access EC/ED without the FBh
               the rest of the BIOS brackets its accesses with, and this BIOS
               has no INT 15h AH=53h service that could unlock it for them. */
            ret = pc110_eced_present(dev->eced_index) ? dev->eced[dev->eced_index] : 0xff;
            break;
        case 0x0100 ... 0x0107:
            if (dev->planar_setup == 0xdf)
                ret = dev->pos[port & 7];
            break;
        case 0x03e1:
            ret = dev->pcic[pcic_reg(dev->pcic_index)];
            if ((dev->pcic_index & 0x3f) == 0x16)
                ret &= 0xdf; /* software card detect reads 0 */
            if (((dev->pcic_index & 0x3f) == 0x04) && !(dev->pcic[0x1e] & 0x04)) {
                /* card status change: acknowledged by the read (unless
                   explicit write-back mode, global control 1Eh bit 2) */
                dev->pcic[dev->pcic_index] = 0x00;
                pcic_update_irq(dev, dev->pcic_index & 0xc0);
            }
            break;
        case 0x1160:
            ret = dev->font_bank;
            break;
        case 0x1162:
            ret = dev->font_segment;
            break;
        case 0x1163:
            ret = dev->font_enable;
            break;
        case 0x15e0: case 0x15e1: case 0x15e2:
        case 0x25e0: case 0x25e1: case 0x25e2:
        case 0x35e0: case 0x35e1: case 0x35e2:
            ret = pc110_ink_read(dev, port);
            break;
        case 0x15eb:
            /* BOWMAN index/data window. Register 1 bit 1 = BOWMAN's FDD_IO pin,
               wired to DOCK_FDD_DETECTFDD (schematic sheet 10): 0 while the
               external floppy drive is attached (the real board reads FDh
               docked with its drive, FFh undocked); INT 19h skips the floppy
               when it reads 1. Here: 0 when drive A: is configured. */
            ret = dev->eca[dev->eca_index];
            if ((dev->eca_index == 1) && dev->in_ext_fdd)
                ret &= ~0x02;
            /* 01h bit 0: activity latch, 0 after a request on one of the
               IRQ lines BOWMAN watches (pc110_irq_hook), back to 1 once
               read. The INT 16h idle hook (F000:F2F8) reads it on every
               keyboard poll and reports idle (SMI 8400h) only when it reads
               1. Real board (REGDUMP v2): FCh on the first read after typing
               the command, FDh from then on, no change for 5 s with only
               the timer and the floppy motor running. */
            if (dev->eca_index == 1)
                dev->eca[0x01] |= 0x01;
            /* 27h: event latches, released by reading (pc110_kbc_event) */
            if (dev->eca_index == 0x27)
                dev->eca[0x27] |= 0x02;
            break;
        case 0x35eb:
            ret = dev->ecb[dev->ecb_index];
            /* PLUTO register 04h bits 1-0: the memory card's RAM_ID1/RAM_ID0
               pins (wired to PLUTO, pulled up: 3 = no card). The SMM memory
               report (E000:C202) and the BIOS read them here. */
            if (dev->ecb_index == 0x04)
                ret = (ret & 0xfc) | dev->card_id;
            /* 04h bits 6-5: the CF slot's card detect, IDE_CF_CD2#/CD1#
               (PLUTO pins 1, 2; schematic sheets 15, 23), 0 with a card in.
               POST (F000:3E0B) reads them after finding a drive at 1F1h
               and sets CMOS 81h bit 5 when both are 0. Real board without
               a CF card: 04h = FEh. */
            if ((dev->ecb_index & 0x1f) == 0x04)
                ret = (ret & ~0x60) | (dev->cf_card ? 0x00 : 0x60);
            /* inputs (real REGDUMP in eight dock/AC/battery conditions):
               04h bits 4-3 = 0 docked, 06h bit 1 and 09h bit 3 = 0 on AC */
            if ((dev->ecb_index & 0x1f) == 0x04)
                ret = (ret & ~0x18) | (dev->in_docked ? 0x00 : 0x18);
            if ((dev->ecb_index & 0x1f) == 0x06)
                ret = (ret & ~0x02) | (dev->in_ac ? 0x00 : 0x02);
            if ((dev->ecb_index & 0x1f) == 0x09)
                ret = (ret & ~0x08) | (dev->in_ac ? 0x00 : 0x08);
            /* 08h bit 0 = the cover switch (0 = closed); bit 2 = 0 after the
               lid moved, back to 1 once read. Real WATCH, which reads 08h
               all the time: closing FFh, FAh, FEh; opening FEh, FFh, FBh,
               FFh. The SMM lid check (3800:50DD) needs bit 2 = 0, so a
               program reading 08h first takes the event: the real board
               does not sleep on the lid while WATCH runs. */
            if ((dev->ecb_index & 0x1f) == 0x08) {
                ret = (ret & ~0x05) | (dev->in_lid_open ? 0x01 : 0x00) | (dev->lid_event ? 0x00 : 0x04);
                dev->lid_event = 0;
            }
            /* 12h: POST writes FFh (table at F000:DC73) and the real board
               reads back 80h, so bits 6-0 do not read back */
            if ((dev->ecb_index & 0x1f) == 0x12)
                ret &= 0x80;
            break;
        default:
            break;
    }

    pc110_unlock_track(dev, port);
    if (pc110_asiclog && ((port == 0x15ea) || (port == 0x15eb) || (port == 0x35ea) || (port == 0x35eb) || (port == 0x98) || ((port >= 0x15e0) && (port <= 0x15e7)) || (port == 0x3e0) || (port == 0x3e1)))
        pc110_log("ASIC R %04X %02X %02X %04X:%04X %c\n", port,
                  (port >= 0x3000) ? dev->ecb_index : ((port >= 0x1000) ? dev->eca_index : ((port == 0x3e1) ? dev->pcic_index : 0)), ret,
                  CS, cpu_state.pc, in_smm ? 'S' : '-');
    if (in_smm && pc110_smmlog)
        pc110_log("SMM in  %04X = %02X\n", port, ret);
    return ret;
}

/* DEBUG (temporary): I/O made by code below A000h (Easy-Setup, programs) */
extern void (*io_trace_hook)(int wr, int size, uint16_t port, uint32_t val);
extern const device_t pc110_modem_device; /* m_at_pc110_modem.c */
extern void           pc110_modem_power(int on);

static int pc110_iolog = 0;

/* ---- VL82C420 power management: six device timers in block 2 ----
   Worked out from the SMM handler (no datasheet; hwnotes/PM_TIMERS.md):
   - Timer n (n = 0-5, bit 1 << n) has four registers at C0h + 8n
     (descriptor table 3800:5D07): +0/+1 = the device's I/O address,
     +2 = control: bits 3-0 = address bits ignored when matching (CAh=A1h:
     3F2h/3F3h, D2h=24h: 60h/64h), bit 7 = trap accesses (set by the SMM
     handler when it has powered the device down, 3800:174A), +3 = the idle
     timeout in 4.096 s units (3800:0C73/0D09: ms * 1000 / 4096, at least 2).
   - B9h bit n runs timer n (3800:1737/1769).
   - A timer that runs out sets BAh bit n and SMI source B7h bit 3 (handler
     3800:15D5: the device goes to state 2, BAh is written 0).
   - A trapped access sets BBh bit n and SMI source B7h bit 4 (handler
     3800:15EA: the device goes back to state 1, BBh is written 0).
   Assumed (not visible in the code): an access to the device's ports
   outside SMM restarts its count, the count runs on a free 4.096 s clock,
   and accesses made by the SMM handler itself are neither counted nor
   trapped (the chipset sees SMIACT#). */
#define PC110_PM_TICK_US 4096000.0
/* The software SMI timer (82360SL SUS_WRN_TMR_SSMI, BFh) counts "1 ms" units:
   32 cycles of the 32.768 kHz clock. BFh = 80h gives 125.0 ms, as measured on
   the real board (SMITIME S: 124, 249, ... 874 ms). */
#define PC110_SSMI_UNIT_US (32.0 * 1000000.0 / 32768.0)

/* ---- 82360SL SMI logic (block 2 B6h/B7h/BDh) ----
   SM_REQ_STS (B7h) bits 0-6 are the SMI sources: 0 SSMI (software SMI
   timer), 1 HW_SUSREQ (suspend request: suspend/resume button, battery,
   auto power-off), 2 GSTDBY (global standby timer), 3 LSTDBY (local
   standby timers), 4 LTRP (local I/O traps), 5 ASMI (software SMI port),
   6 EXTSMI. A source sets its bit only when enabled: SM_REQ_CNTRL (B6h)
   bit 7 enables power management as a whole and bits 1-6 the sources
   (bit 0 runs the SSMI timer itself, bit 5 is the warning beep, not a
   source; ASMI is enabled by SYS_EVNT_CFG2 B5h bit 2). SMI# is asserted
   while a status bit is set; after asserting it the 82360SL waits for a
   write to SMI_CLR (BDh), the last thing the handler does before RSM
   (3800:5BB7), and asserts it again then if a source is still set.
   B7h bit 7 is SYS_IN_STDBY, set and cleared by software. */
static void
pc110_smi_assert(pc110_t *dev)
{
    if (!dev->smi_armed || !(dev->block2[0xb7] & 0x7f))
        return;
    dev->smi_armed = 0;
    smi_raise();
}

static int
pc110_smi_enabled(pc110_t *dev, uint8_t src)
{
    uint8_t cntrl = dev->block2[0xb6];

    switch (src) {
        case 0x20:
            return !!(dev->block2[0xb5] & 0x04);
        case 0x01:
            return !!(cntrl & 0x80);
        default:
            return (cntrl & 0x80) && (cntrl & src);
    }
}

static void
pc110_pm_smi(pc110_t *dev, uint8_t src)
{
    if (!pc110_smi_enabled(dev, src))
        return;
    dev->block2[0xb7] |= src;
    /* A suspend request is also a stop-break event: it ends a stop clock
       (standby) when stop-break events are on (STP_BRK_CFG2 B2h bit 0).
       Only a request with a cause in SPND_STS (B8h bit 0 auto power-off,
       1 battery low, 2 button = lid): the 8 s status check (F6h, no cause)
       leaves the standby alone, or the battery standby would end within
       8 s. */
    if ((src == 0x02) && (dev->block2[0xb8] & 0x07) && dev->standby && (dev->block2[0xb2] & 0x01)) {
        dev->standby  = 0;
        cpu_power_off = 0;
        if (pc110_smmlog)
            pc110_log("PC110: standby ends (HW_SUSREQ)\n");
    }
    pc110_smi_assert(dev);
}

/* Auto power-off (82360SL): while SYS_IN_STDBY (B7h bit 7) is set and
   APWR_TMR is enabled (F0h bit 7), APWR_TMR counts ((F0h & 7Fh) << 8 | F1h)
   4.096 s units with no system event; then SUS_WRN_TMR_APWR (F4h, 128 ms
   units) runs and ends in HW_SUSREQ with APWR_OFF_SUSREQ (SPND_STS B8h
   bit 0). A count of 0 is taken as off. */
static void
pc110_apwr_warn(void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    if (!(dev->block2[0xb7] & 0x80) || !(dev->block2[0xf0] & 0x80))
        return;
    if (pc110_smmlog)
        pc110_log("PC110: auto power-off (HW_SUSREQ)\n");
    dev->block2[0xb8] |= 0x01;
    pc110_pm_smi(dev, 0x02);
}

/* A system event (an IRQ enabled in SYS_EVNT_CFG0/1, B3h/B4h, with
   SYS_EVNT_EN, B5h bit 0) reloads the global standby and auto power-off
   timers and stops the power-off warning. */
static void
pc110_sys_event(pc110_t *dev)
{
    dev->idle_count = 0;
    dev->apwr_count = 0;
    timer_disable(&dev->apwr_warn);
}

static void
pc110_pm_reload(pc110_t *dev, int n)
{
    dev->pm_count[n] = dev->block2[0xc3 + (n << 3)];
}

static void
pc110_pm_access(pc110_t *dev, uint16_t port)
{
    uint8_t trap = 0;

    for (int n = 0; n < 6; n++) {
        const uint8_t *r    = &dev->block2[0xc0 + (n << 3)];
        uint16_t       addr = r[0] | (r[1] << 8);
        uint16_t       mask = ~(uint16_t) (r[2] & 0x0f);

        if (!addr || ((port ^ addr) & mask))
            continue;
        if (r[2] & 0x80)
            trap |= 1 << n;
        if (dev->block2[0xb9] & (1 << n))
            pc110_pm_reload(dev, n);
    }
    if (trap) {
        if (pc110_smmlog)
            pc110_log("PC110: PM trap %02X on port %04X at %04X:%04X\n", trap, port, CS, cpu_state.pc);
        dev->block2[0xbb] |= trap;
        dev->smfilo = dev->io_wcycle;
        pc110_pm_smi(dev, 0x10);
        /* the SMI comes from this I/O cycle: the CPU keeps where the I/O
           instruction is, for the I/O restart (SMRAM FF00h) */
        if (smi_line)
            io_cycle_smi = 1;
    }
}

/* Software SMI timer: SM_REQ_CNTRL (B6h) bit 0 going 0 -> 1 starts it with
   SUS_WRN_TMR_SSMI (BFh) units; when it runs out, SMI source B7h bit 0. It
   runs once: the SMM's tick handler (3800:181D) and the default handler for
   the source (3800:10F8) start it again by taking bit 0 low and high. Taking
   bit 0 low stops it. The SMM's wait (3800:1881) sets bit 0 and then BFh =
   80h, so a BFh write while the timer runs is taken as the new timeout
   counted from the start (assumed: the count is compared with BFh). */
static double
pc110_ssmi_us(pc110_t *dev)
{
    return (dev->block2[0xbf] ? dev->block2[0xbf] : 256) * PC110_SSMI_UNIT_US;
}

static void
pc110_ssmi_start(pc110_t *dev)
{
    dev->ssmi_total_us = pc110_ssmi_us(dev);
    timer_set_delay_u64(&dev->smi_tick, (uint64_t) (dev->ssmi_total_us * TIMER_USEC));
}

static void
pc110_ssmi_retime(pc110_t *dev)
{
    double left;

    if (!timer_is_enabled(&dev->smi_tick))
        return;
    left = pc110_ssmi_us(dev) - (dev->ssmi_total_us - timer_get_remaining_us(&dev->smi_tick));
    dev->ssmi_total_us = pc110_ssmi_us(dev);
    timer_set_delay_u64(&dev->smi_tick, (uint64_t) (((left > 1.0) ? left : 1.0) * TIMER_USEC));
}

static void
pc110_smi_tick(void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    /* After a resume, POST (F000:3405, shutdown code 0Eh) starts the timer
       with BFh = 20h and B6h = 81h; the SMM's table sends source B7h bit 7
       to the resume handler 3800:1336, which puts the saved state back and
       RSMs into the suspended program. The SMM never sets bit 7 itself
       before suspending, so the chip evidently flags the resume there
       (82360SL: SYS_IN_STDBY); here bit 7 comes with this first SMI. */
    if (dev->resume_pending) {
        dev->resume_pending = 0;
        dev->block2[0xb7] |= 0x80;
        dev->smi_armed = 0;
        smi_raise();
    } else
        pc110_pm_smi(dev, 0x01);
}

/* The status check timer: B6h bit 1 going 0 -> 1 starts it; F6h seconds
   later it raises SMI source B7h bit 1. The handler (3800:50DD) looks at
   the causes in B8h (bit 0/2: suspend request, lid; bit 1: battery low) and,
   with none, only restarts it (3800:6567: F6h = FFh, B6h bit 1 low and
   high again, F6h back). F6h is virtual register B4h (NVRAM 34h = 08h): the
   real board shows an SMI every 8.0 s (SMITIME).
   82360SL names: B6h bit 1 = HW_SUSREQ_EN (taking it low clears the
   suspend/resume button flip-flop), F6h = SUS_WRN_TMR_SRBTN, B7h bit 1 =
   HW_SUSREQ. The 82360SL counts that timer in 128 ms units; on this chip
   the measured 8.0 s with F6h = 08h gives 1 s units. */
static void
pc110_stat_tick(void *priv)
{
    pc110_t *dev = (pc110_t *) priv;
    uint8_t  n   = dev->block2[0xf6];

    if (!(dev->block2[0xb6] & 0x02) || !n || (n == 0xff))
        return;
    if (++dev->stat_secs >= n) {
        dev->stat_secs = 0;
        pc110_pm_smi(dev, 0x02);
        return;
    }
    timer_on_auto(&dev->stat_timer, 1000000.0);
}

static void
pc110_stat_start(pc110_t *dev)
{
    dev->stat_secs = 0;
    timer_on_auto(&dev->stat_timer, 1000000.0);
}

static void
pc110_pm_tick(void *priv)
{
    pc110_t *dev = (pc110_t *) priv;
    uint8_t  out = 0;

    /* SYS_IN_STDBY (B7h bit 7) blocks local and further global standby
       requests (their timers hold); the auto power-off timer runs instead */
    if (dev->block2[0xb7] & 0x80) {
        uint16_t lim = ((dev->block2[0xf0] & 0x7f) << 8) | dev->block2[0xf1];

        if ((dev->block2[0xf0] & 0x80) && lim && !timer_is_enabled(&dev->apwr_warn) &&
            (++dev->apwr_count >= lim)) {
            dev->apwr_count = 0;
            timer_set_delay_u64(&dev->apwr_warn,
                                (uint64_t) ((dev->block2[0xf4] ? dev->block2[0xf4] : 256) * 128000.0 * TIMER_USEC));
        }
        timer_on_auto(&dev->pm_timer, PC110_PM_TICK_US);
        return;
    }
    for (int n = 0; n < 6; n++) {
        if (!(dev->block2[0xb9] & (1 << n)) || !dev->pm_count[n])
            continue;
        if (!--dev->pm_count[n])
            out |= 1 << n;
    }
    if (out) {
        if (pc110_smmlog)
            pc110_log("PC110: PM timer %02X ran out\n", out);
        dev->block2[0xba] |= out;
        pc110_pm_smi(dev, 0x08);
    }
    /* The system idle timer: F2h:F3h in 4.096 s units, written by the SMM
       from the power profile (3800:0C4D: minutes from the virtual registers
       through 3800:0D09); on battery 0093h = 10 min, on AC 0 = off. Taken
       as the 82360SL GSTDBY_TMR: reloaded by system events (pc110_irq_hook)
       and ending in SMI source B7h bit 2, whose handler
       (3800:248B -> 14BC) is the standby. */
    {
        uint16_t lim = (dev->block2[0xf2] << 8) | dev->block2[0xf3];

        if (lim && !dev->suspended && !dev->powered_off && (++dev->idle_count >= lim)) {
            dev->idle_count = 0;
            if (pc110_smmlog)
                pc110_log("PC110: idle timer ran out (standby SMI)\n");
            pc110_pm_smi(dev, 0x04);
        }
    }
    timer_on_auto(&dev->pm_timer, PC110_PM_TICK_US);
}

/* ---- 82360SL internal bus unit (IBU) I/O registers ----
   Reachable while the IBU is open: CPUPWRMODE (22h) bits 3-1 = 101b
   (Intel's open_ibu; the PC110's SMM does the same, 3800:16C4-16D0).
   SMFILO (SMFILOL/SMFILOH on the 486SL): the PC110 reads 12 dwords from
   700h on an I/O trap SMI (REP INSD to SMRAM 032Dh, 3800:16D3) and does not
   look at them. Intel's book calls it a stack of the I/O cycles before SMM;
   on the real board (FILODUMP/FILOTEST, 2026-12-08) it is one dword:
   - every read gives the same value (nothing is taken off), and 700h-707h
     read as the same 4 bytes twice (704h = 700h, 705h = 701h, ...);
   - bits 31-16 = the port with bits 1-0 clear, bits 4-1 = BE3#-BE0#
     (0 = byte used), bits 0 and 5 = 1, the rest 0: a trapped
     OUT 3F2h,0Ch gave 03F00037h; no data is kept;
   - it is the last I/O write cycle, taken when an I/O trap SMI comes: a
     trapped write shows itself, a trapped IN AL,3F4h showed the timer
     interrupt's EOI (OUT 20h: 0020003Dh) made before it, the BIOS's I/O
     delay OUT 4Fh (004C002Fh) and the FDC's 3F5h (03F4003Bh) showed after
     floppy reads and writes. Other SMIs (the 125 ms tick, the software
     SMI on OUT 15EEh) and reads do not change it.
   Bits 0 and 5 may be the cycle type (W/R#, D/C#); only writes were seen.
   The memory-control unit (22h bits 3-1 = 001b) has a register at 704h
   whose bit 0 the SMM (3800:07F5) and the resume POST (F000:33AB) wait
   for; it reads FFh here. */
static int
pc110_ibu_open(pc110_t *dev)
{
    return (dev->cfg22 & 0x0e) == 0x0a;
}

static uint32_t
pc110_ibu_readl(UNUSED(uint16_t port), void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    return pc110_ibu_open(dev) ? dev->smfilo : 0xffffffff;
}

static uint16_t
pc110_ibu_readw(uint16_t port, void *priv)
{
    return pc110_ibu_readl(port, priv) >> ((port & 2) << 3);
}

static uint8_t
pc110_ibu_read(uint16_t port, void *priv)
{
    return pc110_ibu_readl(port, priv) >> ((port & 3) << 3);
}

static void
pc110_io_trace(int wr, int size, uint16_t port, uint32_t val)
{
    pc110_t *dev = pc110_dev;

    pc110_bus_time(size, port);
    if (dev && !in_smm) {
        if (wr)
            dev->io_wcycle = ((uint32_t) (port & ~3) << 16) | 0x21 |
                             ((~(((1 << size) - 1) << (port & 3)) & 0x0f) << 1);
        for (int i = 0; i < size; i++)
            pc110_pm_access(dev, port + i);
    }
    /* block 2 2Eh reads back the last index written to the RTC port 70h
       (the SMI dispatcher saves it at 3800:5B43 and restores 70h from it
       before RSM) */
    if (dev && wr && (port == 0x70))
        dev->block2[0x2e] = val;
    /* block 2 also keeps copies of the write-only DMA registers (real board,
       REGDUMP after a floppy read: 04h/05h = 98h/01h = the last bytes
       written to the channel 2 address and count ports, 0Ah = 46h = the
       channel 2 mode; the rest AAh from the POST DMA test):
       00h-07h = ports 00h-07h, 08h-0Bh = mode (port 0Bh) per channel,
       90h-97h = ports C0h-CEh, 98h-9Bh = mode (port D6h) per channel */
    if (dev && wr) {
        if (port <= 0x07)
            dev->block2[port] = val;
        else if (port == 0x0b)
            dev->block2[0x08 + (val & 3)] = val;
        else if ((port >= 0xc0) && (port <= 0xce) && !(port & 1))
            dev->block2[0x90 + ((port - 0xc0) >> 1)] = val;
        else if (port == 0xd6)
            dev->block2[0x98 + (val & 3)] = val;
        /* 29h: the last byte written to the FDC digital output register
           3F2h (real board: 1Ch right after DOS read the floppy, 0Ch once
           the motor is off; writes to port 61h do not change it, SHADTEST) */
        /* 40h-45h: the PIT reload values, LSB/MSB per channel (real board:
           0000h, 0012h, 0550h = the clock, the refresh, the beep) */
        else if (port == 0x43) {
            int ch = val >> 6;

            if ((ch < 3) && (val & 0x30)) {
                dev->pit_rw[ch] = (val >> 4) & 3;
                dev->pit_hi[ch] = 0;
            }
        } else if ((port >= 0x40) && (port <= 0x42)) {
            int ch = port - 0x40;
            int hi = (dev->pit_rw[ch] == 2) || ((dev->pit_rw[ch] == 3) && dev->pit_hi[ch]);

            dev->block2[0x40 + (ch << 1) + hi] = val;
            if (dev->pit_rw[ch] == 3)
                dev->pit_hi[ch] ^= 1;
        }
        else if (port == 0x3f2)
            dev->block2[0x29] = val;
        /* PIC copies: 22h-25h ICW1-4, 27h OCW2, 28h OCW3 for the master
           (20h/21h), A2h-A8h for the slave (A0h/A1h). The standby handler
           (3800:1585) restores the PICs from them. */
        else if ((port & 0xff7e) == 0x20) {
            int     sl   = (port & 0x80) ? 1 : 0;
            uint8_t base = sl ? 0xa0 : 0x20;

            if (!(port & 1)) {
                if (val & 0x10) {
                    dev->block2[base + 2] = val;
                    dev->pic_icw[sl]      = 2;
                } else if (val & 0x08)
                    dev->block2[base + 8] = val;
                else
                    dev->block2[base + 7] = val;
            } else if (dev->pic_icw[sl]) {
                uint8_t icw1 = dev->block2[base + 2];

                dev->block2[base + 1 + dev->pic_icw[sl]] = val;
                dev->pic_icw[sl]++;
                if ((dev->pic_icw[sl] == 3) && (icw1 & 0x02)) /* single: no ICW3 */
                    dev->pic_icw[sl]++;
                if ((dev->pic_icw[sl] == 4) && !(icw1 & 0x01)) /* no ICW4 */
                    dev->pic_icw[sl] = 0;
                if (dev->pic_icw[sl] > 4)
                    dev->pic_icw[sl] = 0;
            }
        }
    }
    if (!pc110_iolog)
        return;
    if ((!in_smm && (CS < 0xa000)) || ((port >= 0x70) && (port <= 0x76)) || (port == 0x60) || (port == 0x64) || (port == 0x15e8) || (port == 0x15ec) || (port == 0x61) || (port == 0x92) || (port == 0xcf9) || (port == 0x3f0) || (port == 0x3f1))
        pc110_log("IO %04X:%04X %s%c %04X %0*X\n", CS, cpu_state.pc, wr ? "out" : "in ", size == 2 ? 'w' : 'b',
                  port, size * 2, val);
}

static void
pc110_write(uint16_t port, uint8_t val, void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    if (in_smm && pc110_smmlog)
        pc110_log("SMM out %04X = %02X\n", port, val);
    if (pc110_asiclog && ((port == 0x15ea) || (port == 0x15eb) || (port == 0x35ea) || (port == 0x35eb) || (port == 0x98) || ((port >= 0x15e0) && (port <= 0x15e7)) || (port == 0x3e0) || (port == 0x3e1)))
        pc110_log("ASIC W %04X %02X %02X %04X:%04X %c\n", port,
                  (port == 0x35eb) ? dev->ecb_index : ((port == 0x15eb) ? dev->eca_index : ((port == 0x3e1) ? dev->pcic_index : 0)), val,
                  CS, cpu_state.pc, in_smm ? 'S' : '-');
    switch (port) {
        case 0x0022:
            /* CPUPWRMODE unlock as the SMM does it (3800:636A): 23h = 00h,
               then 80h written twice to 22h (byte, then the word 0080h) */
            if ((val & 0x80) && dev->pwr_step && !(dev->cfg23 & 0x01)) {
                if (++dev->pwr_step == 3)
                    dev->pwr_unlock = 1;
            } else
                dev->pwr_step = 0;
            dev->cfg22 = val;
            pc110_cpu_speed(dev);
            break;
        case 0x0023:
            /* bit 0 (bit 8 of the word) = 1 locks CPUPWRMODE again
               (3800:6387 writes it; the board then reads 0108h) */
            if (val & 0x01)
                dev->pwr_unlock = dev->pwr_step = 0;
            else if (!dev->pwr_step)
                dev->pwr_step = 1;
            /* Writing 22h/23h does not lock block 2: the SMM I/O-trap
               handler (3800:16B2) rewrites them and goes on writing block 2
               without unlocking again. The lock is block-2 FAh = 01h. */
            dev->cfg23 = val;
            break;
        case 0x0024:
            dev->block2_index = val;
            break;
        case 0x0025:
            if (dev->block2_gate) {
                uint8_t i = dev->block2_index;

                if (i == 0xb7) {
                    /* SM_REQ_STS: bits 0-6 are cleared by writing 0, bit 7
                       (SYS_IN_STDBY) is plain read/write; setting it starts
                       the auto power-off count from 0 */
                    if (val & ~dev->block2[0xb7] & 0x80) {
                        dev->apwr_count = 0;
                        timer_disable(&dev->apwr_warn);
                    }
                    dev->block2[0xb7] = (dev->block2[0xb7] & val & 0x7f) | (val & 0x80);
                } else if (i == 0xbd) {
                    /* SMI_CLR: SMI# may be asserted again, at once if a
                       source is still pending */
                    dev->smi_armed = 1;
                    pc110_smi_assert(dev);
                } else {
                    uint8_t old = dev->block2[i];

                    /* FBh bits 4-3 are status inputs: the SMM handler
                       writes 00h (3800:0BA6, 1471) and the real board still
                       reads 18h. POST suspends the machine when bit 3 reads
                       0 (F000:3FEB, SMI 8200h CX=FF02h). */
                    if (i == 0xfb)
                        val = (val & ~0x18) | (old & 0x18);
                    dev->block2[i] = val;
                    /* 84h/85h: address of the software SMI port */
                    if ((i == 0x84) || (i == 0x85))
                        pc110_smi_port_map(dev);
                    /* FAh = 01h locks block 2 again (POST F000:DBB1, SMM
                       3800:63AC on the way out of every SMI); it is opened
                       by reading FC23h, F023h, C023h, 23h */
                    if ((i == 0xfa) && (val & 1))
                        dev->scamp_gate = dev->block2_gate = 0;
                    /* FFh = 82h: the SMM suspend path (3800:1328) powers the
                       machine down here and HLTs; the CPU stays halted in
                       SMM until pc110_resume() */
                    if ((i == 0xff) && (val & 0x80) && in_smm) {
                        dev->suspended = 1;
                        pc110_vol_apply(dev);
                        pc110_log("PC110: suspend (block 2 FFh=%02X) at %04X:%04X\n", val, CS, cpu_state.pc);
                    }
                    if ((i == 0xb6) && (val & ~old & 0x02))
                        pc110_stat_start(dev);
                    /* taking HW_SUSREQ_EN low clears the suspend/resume
                       button flip-flop (SPND_STS B8h bit 2) */
                    if ((i == 0xb6) && (old & ~val & 0x02))
                        dev->block2[0xb8] &= ~0x04;
                    /* B6h bit 0: the software SMI timer (pc110_ssmi_start) */
                    if (i == 0xb6) {
                        if (val & ~old & 0x01)
                            pc110_ssmi_start(dev);
                        else if (!(val & 0x01))
                            timer_disable(&dev->smi_tick);
                    }
                    if ((i == 0xbf) && (dev->block2[0xb6] & 0x01))
                        pc110_ssmi_retime(dev);
                    /* a timer that is started, or given a new timeout,
                       counts from the full timeout */
                    if (i == 0xfe)
                        pc110_smout(dev);
                    if (pc110_smilog && (i == 0xfe))
                        pc110_log("PC110: FEh (SMOUT) = %02X at %04X:%04X%s\n", val, CS, cpu_state.pc, in_smm ? " SMM" : "");
                    if (i == 0xb9) {
                        for (int n = 0; n < 6; n++)
                            if ((val & ~old) & (1 << n))
                                pc110_pm_reload(dev, n);
                    } else if ((i >= 0xc0) && (i <= 0xef) && ((i & 7) == 3))
                        pc110_pm_reload(dev, (i - 0xc0) >> 3);
                }
            }
            break;
        case 0x0074:
            dev->scamp_index = val & 0x7f;
            break;
        case 0x0076:
            if (dev->nvr) {
                dev->nvr->regs[0x80 | dev->scamp_index] = val;
                nvr_dosave = 1;
            }
            break;
        case 0x0094:
            dev->planar_setup = val;
            break;
        case 0x0098:
            /* PLUTO: bit 2 = NOT BIOSROM_A17, bit 3 = flash VPP and WE#,
               bits 1-0 = the flash write lock POST sets before booting; once
               set it stays until reset (flasher/xflash/README.md) */
            dev->planar_control = val | (dev->planar_control & 0x03);
            pc110_update_decode(dev);
            break;
        case 0x00ec:
            dev->eced_index = val; /* 8-bit index, read back (CHIPDUMP) */
            break;
        case 0x00ed:
            if (pc110_smmlog)
                pc110_log("PC110: EC/ED %02X <- %02X (gate %d) at %04X:%04X smm %d\n", dev->eced_index, val,
                          dev->eced_gate, CS, cpu_state.pc, in_smm);
            pc110_eced_write(dev, dev->eced_index, val);
            if ((dev->eced_index >= 0x0d) && (dev->eced_index <= 0x12))
                pc110_shadow_update(dev);
            if ((dev->eced_index == 0x02) || (dev->eced_index == 0x03))
                pc110_dram_update(dev);
            if (dev->eced_index == 0x0c)
                pc110_update_decode(dev); /* ROMMOV: where ROMCS# goes */
            break;
        case 0x00f9:
            dev->eced_gate = 0;
            if (pc110_smmlog)
                pc110_log("PC110: EC/ED lock (F9h) at %04X:%04X smm %d\n", CS, cpu_state.pc, in_smm);
            break;
        case 0x00fb:
            dev->eced_gate = 1;
            if (pc110_smmlog)
                pc110_log("PC110: EC/ED unlock (FBh) at %04X:%04X smm %d\n", CS, cpu_state.pc, in_smm);
            break;
        case 0x0100 ... 0x0107:
            if (dev->planar_setup == 0xdf)
                dev->pos[port & 7] = val;
            break;
        case 0x0190:
            dev->last_ckpt = val;
            pc110_log("POST 190=%02X at %04X:%04X\n", val, CS, cpu_state.pc);
            break;
        case 0x0191:
            pc110_log("POST 191=%02X\n", val);
            break;
        case 0x03e0:
            dev->pcic_index = val;
            break;
        case 0x03e1:
            {
                uint8_t sock = dev->pcic_index & 0xc0;

                switch (dev->pcic_index & 0x3f) {
                    case 0x00: /* identification and revision */
                    case 0x01: /* interface status (card detect etc.) */
                    case 0x3a:
                        break;
                    case 0x04: /* card status change */
                        if (dev->pcic[0x1e] & 0x04) /* explicit write-back: 1 clears */
                            dev->pcic[dev->pcic_index] &= ~val;
                        break;
                    case 0x16: /* card detect and general control */
                        dev->pcic[dev->pcic_index] = val & 0xdf;
                        /* bit 5: software card detect interrupt, works like a
                           real card detect change when 05h bit 3 enables it */
                        if ((val & 0x20) && (dev->pcic[sock | 0x05] & 0x08))
                            dev->pcic[sock | 0x04] |= 0x08;
                        break;
                    default:
                        dev->pcic[pcic_reg(dev->pcic_index)] = val;
                        break;
                }
                pcic_update_irq(dev, sock);
            }
            break;
        case 0x1160:
            dev->font_bank = val; /* 8 bits kept, bit 7 not an address (FONTCHK) */
            break;
        case 0x1162:
            dev->font_segment = val & 0xfe; /* bit 0 not kept: 8 KB steps (FONTCHK) */
            pc110_font_update(dev);
            break;
        case 0x1163:
            dev->font_enable = val & 1;
            pc110_font_update(dev);
            break;
        case 0x15e0: case 0x15e1: case 0x15e2:
        case 0x25e0: case 0x25e1: case 0x25e2:
        case 0x35e0: case 0x35e1: case 0x35e2:
            pc110_ink_write(dev, port, val);
            break;
        case 0x0302:
            dev->reg302 = (dev->reg302 & 0xff00) | val;
            pc110_smram_update(dev);
            if (pc110_smmlog)
                pc110_log("PC110: 302h <- %02X at %04X:%04X smm %d\n", val, CS, cpu_state.pc, in_smm);
            break;
        case 0x0303:
            dev->reg302 = (dev->reg302 & 0x00ff) | (val << 8);
            break;
        case 0x15ea:
            dev->eca_index = val & 0x3f;
            break;
        case 0x15eb:
            if (dev->eca_index == 0x22) {
                pc110_vol_write(dev, val);
                break;
            }
            dev->eca[dev->eca_index] = val;
            if ((dev->eca_index == 0x20) || (dev->eca_index == 0x21))
                pc110_audio_route(dev);
            break;
        case 0x35ea:
            dev->ecb_index = val & 0x1f;
            break;
        case 0x35eb:
            dev->ecb[dev->ecb_index] = val;
            /* 06h bit 7 = VGACONT_STNDBY# (1 = low), bit 4 = the panel off
               (vid_chips_65535.c) */
            if (dev->ecb_index == 0x06) {
                f65535_set_stndby(val & 0x80);
                f65535_set_panel_power(!(val & 0x10));
            }
            if (dev->ecb_index == 0x02) {
                pc110_audio_route(dev);
                pc110_modem_power(!(val & 0x01)); /* MODEM_ENABLE, sheet 28 */
            }
            break;
        default:
            break;
    }
}

/* ---- initial register images ---------------------------------------------- */

static void
pc110_regs_init(pc110_t *dev)
{
    static const struct { uint8_t i, v; } block2_init[] = {
        { 0x08, 0x40 }, { 0x09, 0x41 }, { 0x0a, 0x42 }, { 0x0b, 0x43 },
        { 0x0e, 0x00 }, { 0x0f, 0x0f }, { 0x22, 0x11 }, { 0x23, 0x08 },
        { 0x24, 0x04 }, { 0x25, 0x01 }, { 0x26, 0x00 }, { 0x27, 0x20 },
        { 0x28, 0x0b }, { 0x29, 0x0c }, { 0x2a, 0x00 }, { 0x2b, 0x08 },
        { 0x2e, 0x80 }, { 0x40, 0x00 }, { 0x41, 0x00 }, { 0x42, 0x12 },
        { 0x43, 0x00 }, { 0x44, 0x50 }, { 0x45, 0x05 }, { 0x4e, 0x00 },
        { 0x60, 0x00 }, { 0x61, 0x01 }, { 0x62, 0x00 }, { 0x65, 0x00 },
        { 0x66, 0x00 }, { 0x70, 0x02 }, { 0x84, 0xee }, { 0x85, 0x15 },
        { 0x98, 0xc0 }, { 0x99, 0x41 }, { 0x9a, 0x42 }, { 0x9b, 0x43 },
        { 0x9c, 0xaa }, { 0x9d, 0xaa }, { 0x9e, 0x00 }, { 0x9f, 0x0e },
        { 0xa2, 0x11 }, { 0xa3, 0x70 }, { 0xa4, 0x02 }, { 0xa5, 0x01 },
        { 0xa6, 0x00 }, { 0xa7, 0x20 }, { 0xa8, 0x0b }, { 0xb0, 0xba },
        { 0xb1, 0x9e }, { 0xb2, 0xf0 }, { 0xb3, 0x5a }, { 0xb4, 0x50 },
        { 0xb5, 0xf1 }, { 0xb6, 0x00 }, { 0xb7, 0x00 }, { 0xb8, 0x00 },
        { 0xb9, 0x40 }, { 0xba, 0x00 }, { 0xbb, 0x00 }, { 0xbc, 0x02 },
        { 0xbe, 0x10 }, { 0xbf, 0x14 }, { 0xc0, 0x00 }, { 0xc1, 0x00 },
        { 0xc2, 0x00 }, { 0xc8, 0xf2 }, { 0xc9, 0x03 }, { 0xca, 0xa1 },
        { 0xcb, 0x02 }, { 0xd0, 0x60 }, { 0xd1, 0x00 }, { 0xd2, 0x24 },
        { 0xd3, 0x00 }, { 0xd8, 0x00 }, { 0xd9, 0x00 }, { 0xda, 0x20 },
        { 0xdb, 0x00 }, { 0xe0, 0x00 }, { 0xe1, 0x00 }, { 0xe2, 0x00 },
        { 0xe8, 0xf4 }, { 0xe9, 0x03 }, { 0xea, 0xa1 }, { 0xeb, 0x02 },
        { 0xf0, 0x80 }, { 0xf1, 0x00 }, { 0xf2, 0x00 }, { 0xf3, 0x00 },
        { 0xf4, 0x10 }, { 0xf5, 0x20 }, { 0xf6, 0x08 }, { 0xf7, 0x07 },
        { 0xf8, 0x0e }, { 0xfb, 0x18 }, { 0xfc, 0xe0 }, { 0xfe, 0x3f },
        { 0xff, 0x00 }
    };
    /* Chipset registers at power on. Read-only ones (and read-only bits) as
       the real board reads them (CHIPDUMP): 00h ID, 0Ah, 19h, 1Ah, 1Bh. The
       registers the VL82C480 datasheet documents take its reset values
       (pp.17-21): 01h RAMTMG FFh, 06h CLKCTL 1Bh, 08h DMACTL 38h, the shadow
       and cache registers 0Dh-18h 00h (everything on the slot bus, so the
       CPU starts from the flash). The rest are not known at power on and
       start at 00h; the BIOS writes all of them before use (init table
       F000:372A and its later setup). */
    static const struct { uint8_t i, v; } eced_init[] = {
        { 0x00, 0x42 }, { 0x01, 0xff }, { 0x06, 0x1b }, { 0x08, 0x38 },
        { 0x0a, 0x03 }, { 0x19, 0x1a }, { 0x1a, 0x04 }, { 0x1b, 0x08 }
    };
    int i;


    memset(dev->block2, 0xff, sizeof(dev->block2));
    memset(dev->pm_count, 0x00, sizeof(dev->pm_count));
    /* 00h-07h and 90h-97h: copies of the DMA address/count ports, filled by
       pc110_io_trace() (the POST DMA test leaves AAh in them) */
    for (i = 0; i < 8; i++)
        dev->block2[i] = dev->block2[0x90 + i] = 0xaa;
    for (i = 0x10; i <= 0x15; i++)
        dev->block2[i] = 0x00;
    for (i = 0; i < (int) (sizeof(block2_init) / sizeof(block2_init[0])); i++)
        dev->block2[block2_init[i].i] = block2_init[i].v;
    pc110_smi_port_map(dev);
    pc110_smout(dev);
    dev->smi_armed  = 1;
    dev->apwr_count = 0;

    memset(dev->eced, 0x00, sizeof(dev->eced));
    for (i = 0; i < (int) (sizeof(eced_init) / sizeof(eced_init[0])); i++)
        dev->eced[eced_init[i].i] = eced_init[i].v;

    /* Ricoh RB5C396 PCIC, both sockets empty. */
    memset(dev->pcic, 0x00, sizeof(dev->pcic));
    for (int i = 0; i < 2; i++)
        if (dev->pcic_irq[i])
            picintc(1 << dev->pcic_irq[i]);
    memset(dev->pcic_irq, 0x00, sizeof(dev->pcic_irq));
    /* 01h = 33h with no card (CD1#/CD2# high), as both sockets read on the
       real board */
    dev->pcic[0x00] = 0x83; dev->pcic[0x01] = 0x33; dev->pcic[0x1f] = 0x80;
    dev->pcic[0x2f] = 0x08; dev->pcic[0x3a] = 0xb2;
    dev->pcic[0x40] = 0x83; dev->pcic[0x41] = 0x33; dev->pcic[0x5f] = 0x80;
    dev->pcic[0x6f] = 0x08; dev->pcic[0x7a] = 0xb2;

    memset(dev->ecb, 0xff, sizeof(dev->ecb));
    /* 04h bits 7-5 and 2 read 1 on the real board in every condition;
       bits 4-3 = 0: docked (the emulated machine has the dock's FDD) */
    dev->ecb[0x00] = 0x00; dev->ecb[0x02] = 0xf5; dev->ecb[0x04] = 0xe4;
    dev->ecb[0x05] = 0xf3; dev->ecb[0x06] = 0x6c; dev->ecb[0x07] = 0xfd;
    dev->ecb[0x09] = 0xf7; dev->ecb[0x0b] = 0xfc; dev->ecb[0x13] = 0xe8;
    dev->ecb[0x14] = 0x35; dev->ecb[0x15] = 0x04;
    dev->ecb[0x10] = 0x00; dev->ecb[0x11] = 0x00; /* real: 00h 00h (12h: 80h) */
    f65535_set_stndby(0);
    f65535_set_panel_power(1);

    /* BOWMAN register file. The registers the BIOS does not set are as the
       real board reads them (REGDUMP, hwnotes/BOWMAN_PLUTO.md; no dock, AC
       and battery): 00h-1Fh FFh (01h bit 1 = 0 when docked; bit 0 = 1 sends
       the BIOS's INT 16h idle hook F000:F37E to the idle SMI 8400h), 27h FFh,
       2Bh-2Fh FF FF B8 88 FF, 30h-3Fh FFh. 20h-26h, 28h-2Ah are written by
       POST and SMM; 29h/2Ah read 01h with a battery. */
    memset(dev->eca, 0xff, sizeof(dev->eca));
    dev->eca[0x20] = 0x00; dev->eca[0x21] = 0x00; dev->eca[0x22] = 0x00;
    dev->eca[0x23] = 0x00; dev->eca[0x24] = 0x00; dev->eca[0x25] = 0x00;
    dev->eca[0x26] = 0x00; dev->eca[0x28] = 0x00;
    dev->eca[0x29] = 0x01; dev->eca[0x2a] = 0x01;
    dev->eca[0x2d] = 0xb8; dev->eca[0x2e] = 0x88;

    memset(dev->pos, 0x00, sizeof(dev->pos));
    dev->pos[2] = 0x01; /* planar VGA enabled */

    dev->scamp_index = dev->block2_index = dev->eced_index = dev->pcic_index = 0;
    dev->ecb_index = dev->eca_index = 0;
    dev->cfg22 = 0x00;
    dev->cfg23 = 0x01;
    pc110_cpu_speed(dev);
    dev->pwr_unlock = dev->pwr_step = 0;
    dev->scamp_gate = dev->block2_gate = dev->eced_gate = dev->unlock_step = 0;
    dev->planar_setup   = 0xff;
    dev->planar_control = 0x00;
    dev->font_bank      = 0x00;
    dev->font_segment   = 0xde;
    dev->font_enable    = 1;
    dev->ink_control    = 0xc0;
    dev->ink_data       = 0x00;
    dev->ink_irq        = 0;
}

/* ---- device ---------------------------------------------------------------- */

static void
pc110_reset(void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    pc110_regs_init(dev);
    dev->bus_hung = 0; /* a reset (power cycle) frees a hung RAS1 access */
    pc110_dram_update(dev);
    dev->reg302 = 0x0000;
    pc110_smram_update(dev);
    if (dev->smram->mapping.exec)
        memset(dev->smram->mapping.exec, 0x00, 0x10000);
    /* the flash keeps its contents (loaded once, at power on); a reset puts
       it back to reading its array */
    dev->flash_state = PC110_FLASH_ARRAY;
    dev->flash_sr    = 0x80;
    pc110_shadow_update(dev);
    pc110_update_decode(dev);
    pc110_font_update(dev);
    pc110_audio_route(dev);
    pc110_modem_power(!(dev->ecb[0x02] & 0x01));
}

/* KBC P27 (SCRLKLED#) falling edge, seen by BOWMAN: the KBC queued a byte
   for DBB1 (command 25h, or its own events). BOWMAN raises SMI with source
   status B7h bit 6; that SMI handler (3800:19D3) reads 15ECh bit 5 and
   fetches the byte with DBB1 command 20h. The Easy-Setup keyboard test
   (SMI 8501h/8A01h 25h,FAh/8500h) checks the byte arrives this way. */
/* Resume from suspend (power switch). The machine resumes through a reset:
   the KBC keeps its system flag, so POST takes the warm path, finds
   shutdown code 0Eh (written by the suspend path, 3800:124A) and goes to
   F000:332A, which needs block 2 B8h bit 3 (the resume event), checks the
   SMRAM checksum and writes B6h = 81h for the resume SMI. Only the CPU is
   reset; memory, SMRAM, the chipset and the MCUs keep their state. */
static void
pc110_resume(pc110_t *dev)
{
    pc110_log("PC110: resume\n");
    dev->suspended      = 0;
    pc110_vol_apply(dev);
    dev->resume_pending = 1;
    dev->block2[0xb8] |= 0x08;
    /* The power-management timers and I/O traps do not survive: the resume
       handler (3800:1336 via 1604) programs B9h and the C2h-EAh controls
       again. Left armed, the keyboard trap fires on POST's first read of
       port 64h (F000:44D0) and the resume goes the wrong way. */
    dev->block2[0xb9] = 0x00;
    for (int n = 0; n < 6; n++)
        dev->block2[0xc2 + (n << 3)] &= 0x7f;
    timer_disable(&dev->smi_tick);
    /* +3V3_STORAGE (the internal flash disk and the CF slot) is +3V3_SWITCHED
       (R300), switched by bPWRGD1#: down while suspended (schematic sheets 2,
       23). The drives come back as from power-on. */
    ide_board_power_cycle(0);
    /* OPL_RESET comes from +5V_SW_SWITCHED, which is down while suspended
       (as is the YM3812's supply), so the OPL2 starts afresh. The ES488
       runs on +5V_SW and ESS_RESET watches +5V_SW (schematic sheets 6,
       21): both stay up while suspended, so the chip keeps its state. */
    ess_x488_opl_reset(pc110_ess());
    softresetx86();
}

/* The lid moves: PLUTO 08h bit 2 latches it (until read). When it closes,
   bit 0 goes to 0,
   block 2 FBh bit 6 latches it (real WATCH), and it is a cause in B8h bit 2
   for the status SMI, source B7h bit 1 (3800:50DD reads PLUTO 08h and the
   cover switch setting, A1h bit 4, and goes on to the suspend). Where the
   hardware puts the cause and whether it raises the SMI at once is not
   seen in the code; the real board took SMIs within a second of closing. */
static void
pc110_lid_smi(void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    dev->block2[0xb8] |= 0x04;
    pc110_pm_smi(dev, 0x02);
}

static void
pc110_lid_change(pc110_t *dev, int open)
{
    dev->lid_event = 1;
    if (!open) {
        dev->block2[0xfb] |= 0x40;
        /* the real board took its first SMI 0.9 s after the lid closed
           (WATCH: 17 ticks); a program that reads PLUTO 08h meanwhile takes
           the event and the SMM handler ignores the lid */
        timer_on_auto(&dev->lid_timer, 900000.0);
    }
}

static int
pc110_onoff(const char *value, int cur)
{
    if (!value)
        return cur;
    if (!strcmp(value, "1") || !strcmp(value, "on") || !strcmp(value, "yes"))
        return 1;
    if (!strcmp(value, "0") || !strcmp(value, "off") || !strcmp(value, "no"))
        return 0;
    return -1;
}

/* machine_control_hook: "power" (0 running, 1 suspended, 2 off), "dock",
   "fdd" (the dock's floppy drive), "ac", "lid", "crt" (a monitor on the
   dock's VGA connector). For the automation interface and the planned
   control window. */
static void pc110_world_save(pc110_t *dev);

extern int  pc110_bat_has_charge(void); /* m_at_pc110_mcu.c */
extern void pc110_pmcu_standby(int on); /* m_at_pc110_mcu.c: +5V_STBY */

/* The power goes: the machine as after the switch (memory lost) */
static void
pc110_power_off(pc110_t *dev, const char *why)
{
    dev->suspended   = 0;
    dev->standby     = 0;
    dev->powered_off = 1;
    pc110_vol_apply(dev);
    cpu_power_off    = 1;
    f65535_set_power(0); /* no power: the panel and the CRT output are dark */
    pc110_log("PC110: power off (%s)\n", why);
    pc110_world_save(dev);
}

/* AC or a battery with charge in it: the main power (VSYS) */
static int
pc110_main_power(const pc110_t *dev)
{
    return dev->in_ac || pc110_bat_has_charge();
}

/* The resume battery (J6, schematic sheet 5): a small cell that holds a
   suspended machine for a few minutes while neither AC nor the battery
   is there, so that the battery can be swapped in suspend. While
   suspended (bPWRGD1# high) Q15/Q5 turn on the boost converter (Q3, Q4,
   L4) that feeds VSYS from it; while running it is charged from
   +3V3_SWITCHED through R313 (300 ohm) and D22. How long it holds and how
   fast it charges are not measured: taken as 5 minutes, and 1 hour to
   charge from empty. Outside world: kept over power cycles. */
#define PC110_RBAT_HOLD   (5.0 * 60.0)
#define PC110_RBAT_CHARGE (60.0 * 60.0)
static double pc110_rbat = PC110_RBAT_HOLD; /* seconds of hold left */

/* Called every MCU slice (dt in seconds). Without main power a running
   machine stops at once, a suspended one lives on the resume battery, and
   with the machine off nothing holds +5V_STBY, so the power MCU stops too
   (it starts again from reset when power comes back). */
void
pc110_supply_tick(double dt)
{
    pc110_t *dev = pc110_dev;

    if (!dev)
        return;
    if (pc110_main_power(dev)) {
        if (!dev->suspended && !dev->powered_off) {
            pc110_rbat += dt * PC110_RBAT_HOLD / PC110_RBAT_CHARGE;
            if (pc110_rbat > PC110_RBAT_HOLD)
                pc110_rbat = PC110_RBAT_HOLD;
        }
        pc110_pmcu_standby(1);
        return;
    }
    if (dev->suspended) {
        pc110_rbat -= dt;
        if (pc110_rbat > 0.0)
            return;
        pc110_rbat = 0.0;
        pc110_power_off(dev, "suspended without AC or battery: the resume battery ran out");
    } else if (!dev->powered_off)
        pc110_power_off(dev, "no AC or battery");
    pc110_pmcu_standby(0);
}

/* "machine rbat [seconds]": the resume battery's hold left */
static int
pc110_rbat_control(const char *value)
{
    if (value)
        pc110_rbat = atof(value);
    return (int) (pc110_rbat + 0.5);
}

static int
pc110_control(const char *name, const char *value)
{
    pc110_t *dev = pc110_dev;
    uint8_t *v   = NULL;
    int      n;

    if (!dev)
        return -1;
    if (!strcmp(name, "power")) {
        /* The switch goes to the power-on logic, not the SMM (schematic).
           On the real board a press while suspended cuts the power (it does
           not resume; opening the lid does); a press while off is a cold
           start. A press while running cuts the power too. Value: 0
           running, 1 suspended, 2 off. */
        if (value && dev->powered_off) {
            if (!pc110_main_power(dev))
                return 2; /* nothing to start on */
            dev->powered_off = 0;
            pc_reset_hard();
            return 0;
        }
        if (value && !dev->powered_off)
            pc110_power_off(dev, "switch");
        pc110_world_save(dev);
        return dev->powered_off ? 2 : dev->suspended;
    }
    if (!strcmp(name, "rbat"))
        return pc110_rbat_control(value);
    if (!strcmp(name, "trackpoint")) {
        /* "fx,fy": the stick force (-1000..1000, x right, y down) */
        int fx = 0;
        int fy = 0;

        if (value && (sscanf(value, "%d,%d", &fx, &fy) != 2))
            return -1;
        pc110_ui_trackpoint(fx, fy);
        return 0;
    }
    if (!strcmp(name, "pen")) {
        /* the MemoPad: "x,y" (0-1000 from the left / top) = pen down there,
           "up" or no value = pen up */
        int x = 0;
        int y = 0;

        if (!value || !strcmp(value, "up")) {
            pc110_ui_memopad(0, 0, 0);
            return 0;
        }
        if (sscanf(value, "%d,%d", &x, &y) != 2)
            return -1;
        pc110_ui_memopad(1, x, y);
        return 0;
    }
    if (!strcmp(name, "lcd")) {
        /* display RAM 0040h-0043h (the four digits), first byte highest */
        uint8_t ram[PC110_LCD_BYTES];
        uint8_t lm;

        if (!pc110_pmcu_lcd(ram, PC110_LCD_BYTES, &lm))
            return -1;
        return (int) (((uint32_t) ram[0] << 24) | (ram[1] << 16) | (ram[2] << 8) | ram[3]);
    }
    if (!strcmp(name, "lcd2")) {
        /* LM (0039h) and display RAM 0044h (the icons) */
        uint8_t ram[PC110_LCD_BYTES];
        uint8_t lm;

        if (!pc110_pmcu_lcd(ram, PC110_LCD_BYTES, &lm))
            return -1;
        return (lm << 8) | ram[4];
    }
    if (!strcmp(name, "battery")) {
        /* the battery pack: 1 = in, 0 = out */
        if (value) {
            n = pc110_onoff(value, 0);
            if (n < 0)
                return -1;
            pc110_ui_battery(n, -1);
        }
        return pc110_ui_get_battery(NULL);
    }
    if (!strcmp(name, "charge")) {
        /* the battery's charge level, % */
        int level;

        if (value)
            pc110_ui_battery(-1, atoi(value));
        pc110_ui_get_battery(&level);
        return level;
    }
    if (!strcmp(name, "pmcuram") || !strcmp(name, "kbcram"))
        /* debugging: a byte of the MCU's address space (value: hex address) */
        return value ? pc110_mcu_peek(name[0] == 'p', (int) strtol(value, NULL, 16)) : -1;
    if (!strcmp(name, "buttons")) {
        /* bit 0 = left (blue) line, bit 1 = right (green) line */
        if (value)
            pc110_ui_buttons(atoi(value));
        return pc110_ui_get_buttons();
    }
    if (!strcmp(name, "dock"))
        v = &dev->in_docked;
    else if (!strcmp(name, "fdd"))
        v = &dev->in_ext_fdd;
    else if (!strcmp(name, "ac"))
        v = &dev->in_ac;
    else if (!strcmp(name, "lid"))
        v = &dev->in_lid_open;
    else if (!strcmp(name, "crt"))
        v = &dev->in_crt;
    else
        return -1;
    n = pc110_onoff(value, *v);
    if (n < 0)
        return -1;
    if ((v == &dev->in_lid_open) && (n != *v)) {
        *v = n;
        pc110_lid_change(dev, n);
        /* opening the lid wakes a suspended machine (the lid switch goes to
           the wake-up request logic; on the real board keys do not wake it
           and the power switch cuts the power) */
        if (n && dev->suspended)
            pc110_resume(dev);
    }
    *v = n;
    /* the RGB outputs reach a monitor only through the dock */
    f65535_set_monitor(dev->in_docked && dev->in_crt);
    pc110_world_save(dev);
    return n;
}

/* ---- the PC110 panel window (qt/qt_pc110panel.cpp) -------------------------
   The window runs on the UI thread. It never touches the machine itself:
   pc110_ui_request() queues a machine_control_hook call, which a timer on
   the CPU thread makes (pc110_ui_poll), the way the automation interface's
   "machine" command is made between pc_run() calls. pc110_ui_get() reads
   the last known values.
   The outside world (lid, dock, the dock's FDD and CRT, AC) is kept here
   over power cycles: a hard reset rebuilds the machine, but it does not
   take the PC110 out of its dock. */
#define PC110_UI_QUEUE 32

typedef struct pc110_ui_req_t {
    char name[16];
    char value[16];
    int  has_value;
} pc110_ui_req_t;

static mutex_t       *pc110_ui_mutex = NULL;
static pc110_ui_req_t pc110_ui_q[PC110_UI_QUEUE];
static int            pc110_ui_qn = 0;

static int     pc110_world_valid = 0;
static uint8_t pc110_world_lid;
static uint8_t pc110_world_dock;
static uint8_t pc110_world_fdd;
static uint8_t pc110_world_ac;
static uint8_t pc110_world_crt;
static int     pc110_power_state = 2; /* 0 running, 1 suspended, 2 off */
/* the status LCD as the panel sees it: PMCU display RAM 0040h-0044h and LM */
static uint8_t pc110_lcd_ram[PC110_LCD_BYTES];
static uint8_t pc110_lcd_lm;

static void
pc110_world_save(pc110_t *dev)
{
    pc110_world_lid   = dev->in_lid_open;
    pc110_world_dock  = dev->in_docked;
    pc110_world_fdd   = dev->in_ext_fdd;
    pc110_world_ac    = dev->in_ac;
    pc110_world_crt   = dev->in_crt;
    pc110_world_valid = 1;
    pc110_power_state = dev->powered_off ? 2 : dev->suspended;
}

int
pc110_ui_lcd(uint8_t *ram)
{
    memcpy(ram, pc110_lcd_ram, PC110_LCD_BYTES);
    return (pc110_lcd_lm & 0x08) ? 1 : 0;
}

int
pc110_ui_present(void)
{
    return pc110_dev != NULL;
}

void
pc110_ui_request(const char *name, const char *value)
{
    if (!pc110_ui_mutex)
        return;
    thread_wait_mutex(pc110_ui_mutex);
    if (pc110_ui_qn < PC110_UI_QUEUE) {
        pc110_ui_req_t *r = &pc110_ui_q[pc110_ui_qn++];

        snprintf(r->name, sizeof(r->name), "%s", name);
        r->has_value = (value != NULL);
        snprintf(r->value, sizeof(r->value), "%s", value ? value : "");
    }
    thread_release_mutex(pc110_ui_mutex);
}

/* The last known value of a control (as "machine <name>" returns it), or
   -1. Read without a lock: these are single bytes, written on the CPU
   thread. */
int
pc110_ui_get(const char *name)
{
    if (!strcmp(name, "power"))
        return pc110_power_state;
    /* the battery pack (1 = in), its charge (%), the resume battery's hold
       left (seconds): plain values, read as they are */
    if (!strcmp(name, "battery"))
        return pc110_ui_get_battery(NULL);
    if (!strcmp(name, "charge")) {
        int level;

        pc110_ui_get_battery(&level);
        return level;
    }
    if (!strcmp(name, "rbat"))
        return (int) (pc110_rbat + 0.5);
    if (!strcmp(name, "rbat_full"))
        return (int) (PC110_RBAT_HOLD + 0.5);
    if (!pc110_world_valid)
        return -1;
    if (!strcmp(name, "lid"))
        return pc110_world_lid;
    if (!strcmp(name, "dock"))
        return pc110_world_dock;
    if (!strcmp(name, "fdd"))
        return pc110_world_fdd;
    if (!strcmp(name, "ac"))
        return pc110_world_ac;
    if (!strcmp(name, "crt"))
        return pc110_world_crt;
    return -1;
}

static void
pc110_ui_poll(void *priv)
{
    pc110_t       *dev = (pc110_t *) priv;
    pc110_ui_req_t req[PC110_UI_QUEUE];
    int            n = 0;

    if (pc110_ui_mutex) {
        thread_wait_mutex(pc110_ui_mutex);
        n = pc110_ui_qn;
        memcpy(req, pc110_ui_q, n * sizeof(pc110_ui_req_t));
        pc110_ui_qn = 0;
        thread_release_mutex(pc110_ui_mutex);
    }
    for (int i = 0; i < n; i++)
        pc110_control(req[i].name, req[i].has_value ? req[i].value : NULL);
    pc110_world_save(dev);
    if (!pc110_pmcu_lcd(pc110_lcd_ram, PC110_LCD_BYTES, &pc110_lcd_lm))
        pc110_lcd_lm = 0;
    timer_on_auto(&dev->ui_timer, 20000.0);
}


/* BOWMAN 01h bit 0: BOWMAN has IRQ1, 3-7, 9-12, 14 and 15 as inputs
   (schematic, BOWMAN sheet; not IRQ0 = timer, IRQ2 = cascade, IRQ8 = RTC,
   IRQ13). A request on any of them clears the bit until it is read. */
/* The F65535 claims its linear window on the local bus (LDEV#); the
   VL82C420 then does not decode DRAM there. 1-32 MB is otherwise the
   chipset's DRAM decode (internal, pc110_dram_*). */
static void
pc110_vga_ldev(uint32_t base, uint32_t size, int claim)
{
    if (claim)
        mem_set_mem_state_both(base, size, MEM_READ_EXTANY | MEM_WRITE_EXTANY);
    else if ((base >= 0x100000) && (base < ((uint32_t) PC110_DRAM_SLICES << 20)))
        mem_set_mem_state_both(base, size, MEM_READ_INTERNAL | MEM_WRITE_INTERNAL);
    else
        mem_set_mem_state_both(base, size, MEM_READ_EXTANY | MEM_WRITE_EXTANY);
}

static void
pc110_irq_hook(uint16_t num)
{
    pc110_t *dev = pc110_dev;

    if (!dev)
        return;
    if (num & 0xdefa)
        dev->eca[0x01] &= ~0x01;
    /* 82360SL system events: an IRQ enabled in SYS_EVNT_CFG0/1 (B3h
       IRQ0-7, B4h IRQ8-15; 5Ah/50h on the real board: IRQ1, 3, 4, 6, 12,
       14) with SYS_EVNT_EN (B5h bit 0, which the standby handler takes low
       while the CPU is stopped, 3800:1531-153C) */
    if ((dev->block2[0xb5] & 0x01) && (num & ((dev->block2[0xb4] << 8) | dev->block2[0xb3])))
        pc110_sys_event(dev);
    /* Stop-break events end the stop clock (FDh read) with no SMI; the
       CPU goes on after the read. With STP_BRK_EN (B2h bit 0):
       - any IRQ when B2h bit 3 is set: the CPU idle of the idle SMIs
         (3800:0A70 sets B2h = F9h, leaves B0h/B1h; DOS waiting for the
         floppy needs IRQ6 and the clock IRQ0 to go on),
       - otherwise an IRQ enabled in STP_BRK_CFG0/1, B0h (IRQ0-7) / B1h
         (IRQ8-15): the standby (3800:1513-154A writes them as the wake-up
         IRQs minus those masked in the PICs).
       HW_SUSREQ is one too (pc110_pm_smi). */
    if (dev->standby && (dev->block2[0xb2] & 0x01) &&
        (num & ((dev->block2[0xb2] & 0x08) ? 0xffff : ((dev->block2[0xb1] << 8) | dev->block2[0xb0])))) {
        dev->standby  = 0;
        cpu_power_off = 0;
        if (pc110_smmlog)
            pc110_log("PC110: standby ends (IRQ %04X)\n", num);
    }
}

/* The AC adapter detect line (VIN_AC_DET) also goes to the KBC (P23, which
   its firmware watches and reports to the host, D008h) and to the power
   MCU (P71): m_at_pc110_mcu.c asks here. 1 = on AC. */
int
pc110_ac_present(void)
{
    return pc110_dev ? pc110_dev->in_ac : 1;
}

/* bPWRGD1# (power good, active low; schematic sheets 2, 5, 12, 16, 20, 21)
   goes to the power MCU's P70: m_at_pc110_mcu.c asks here. The main power
   is down while the machine is suspended (the SMM's block 2 FFh = 82h) or
   switched off. 1 = power good. */
int
pc110_power_good(void)
{
    return pc110_dev ? !(pc110_dev->suspended || pc110_dev->powered_off) : 1;
}

/* The power MCU's timed start (PS2 "ON at": the BIOS sends it the W
   command, "W" + 3 base-36 digits of days ("zzz" = every day) + hhmm). At
   the time its once-a-second tick (DA11h) pulses
   - P55 (P-MCU_11) low-high-low while off: U32A (sheet 4, D = +5V_STBY)
     latches it as PWRON_REQUEST, which clocks the power switch latch U54A
     as a press of SW1 does, so the machine starts;
   - P57 (P-MCU_9) high-low-high while running or suspended: to BOWMAN
     (pin 103). Taken as a wake-up like the lid's; while running it does
     nothing here (what BOWMAN does with it then is not known). */
void
pc110_pmcu_pwron_req(void)
{
    pc110_t *dev = pc110_dev;

    if (!dev || !dev->powered_off || !pc110_main_power(dev))
        return;
    pc110_log("PC110: power on (power MCU, timed start)\n");
    dev->powered_off = 0;
    pc_reset_hard();
    pc110_world_save(dev);
}

void
pc110_pmcu_resume_req(void)
{
    pc110_t *dev = pc110_dev;

    if (!dev)
        return;
    pc110_log("PC110: power MCU wake-up pulse (P57)%s\n", dev->suspended ? ", resume" : "");
    if (dev->suspended) {
        pc110_resume(dev);
        pc110_world_save(dev);
    }
}

/* +5V_SW, the switched 5 V (to the power MCU's P51 through R39): up while
   running or suspended, down when switched off. */
int
pc110_sw5v_on(void)
{
    return pc110_dev ? !pc110_dev->powered_off : 1;
}

void
pc110_kbc_event(void)
{
    pc110_t *dev = pc110_dev;

    if (!dev)
        return;
    if (pc110_smmlog)
        pc110_log("PC110: KBC P27 event (SMI B7h bit 6) at %04X:%04X\n", CS, cpu_state.pc);
    /* BOWMAN latches the edge in its event register 27h, bit 1 active low;
       the SMM handler reads 27h to take the event (3800:19E5, and 3800:19AB
       per DBB1 byte) and nothing writes it, so a read releases it (see the
       15EBh read). Idle 27h = FFh on the real board. */
    dev->eca[0x27] &= ~0x02;
    pc110_pm_smi(dev, 0x40); /* EXTSMI, enabled by B6h bit 6 */
}

static void *
pc110_init(UNUSED(const device_t *info))
{
    pc110_t    *dev = (pc110_t *) calloc(1, sizeof(pc110_t));
    const char *lf  = getenv("PC110_LOG");
    FILE       *f;

    pc110_dev    = dev;
    pc110_dram_init(dev);
    dev->nvr     = (nvr_t *) device_get_priv(&nvr_at_device);
    pc110_smmlog = (getenv("PC110_SMMLOG") != NULL);
    pc110_asiclog = (getenv("PC110_ASICLOG") != NULL);
    pc110_smilog = (getenv("PC110_SMILOG") != NULL);
    pc110_iolog  = (getenv("PC110_IOLOG") != NULL);
    io_trace_hook = pc110_io_trace; /* also the power-management monitor */
    pic_raise_hook = pc110_irq_hook;
    /* SMRAM (30000h-3FFFFh) is not cacheable: the 486SL architecture keeps
       it out of the cache (Intel's SL Architecture, ch. 10). The real
       board's SMIs last 3-4 times what the cached timing gives (SMITIME:
       the 125 ms ticks 120 us, the 8 s status check 519 us). */
    cpu_smm_uncached = 1;
    machine_control_hook = pc110_control;
    f65535_ldev_hook = pc110_vga_ldev;
    /* The IDE bus has the internal flash disk (U42, -CSEL grounded:
       master) and the CF slot (J11, -CSEL open: slave). A drive set up as
       the slave is the card in the CF slot. */
    for (int i = 0; i < HDD_NUM; i++)
        if ((hdd[i].bus_type == HDD_BUS_IDE) && (hdd[i].ide_channel == 1) && hdd[i].fn[0])
            dev->cf_card = 1;
    dev->in_docked   = 1;
    dev->in_ext_fdd  = (fdd_get_type(&drives[0]) != 0);
    dev->in_crt      = 0;
    dev->in_ac       = 1;
    dev->in_lid_open = 1;
    if (pc110_world_valid) {
        /* a power cycle does not change the outside world */
        dev->in_lid_open = pc110_world_lid;
        dev->in_docked   = pc110_world_dock;
        dev->in_ext_fdd  = pc110_world_fdd;
        dev->in_ac       = pc110_world_ac;
        dev->in_crt      = pc110_world_crt;
    }
    pc110_world_save(dev);
    f65535_set_monitor(dev->in_docked && dev->in_crt);
    if (!pc110_ui_mutex)
        pc110_ui_mutex = thread_create_mutex();
    timer_add(&dev->ui_timer, pc110_ui_poll, dev, 0);
    timer_on_auto(&dev->ui_timer, 20000.0);
    timer_add(&dev->pm_timer, pc110_pm_tick, dev, 0);
    timer_add(&dev->smi_tick, pc110_smi_tick, dev, 0);
    timer_add(&dev->stat_timer, pc110_stat_tick, dev, 0);
    timer_add(&dev->lid_timer, pc110_lid_smi, dev, 0);
    timer_add(&dev->apwr_warn, pc110_apwr_warn, dev, 0);
    /* DS1669: non-volatile; start where the BIOS default level 4 puts it */
    dev->vol_pos = 22;
    ess_x488_set_levels(pc110_ess(), PC110_ESS_LEVEL, PC110_OPL_LEVEL);
    pc110_vol_apply(dev);
    sound_set_pc_speaker_filter(pc110_vol_filter_spk, dev);
    pc110_stat_start(dev); /* B6h bit 1 is set from power-on */
    timer_on_auto(&dev->pm_timer, PC110_PM_TICK_US);
    if (lf && !pc110_logf)
        if ((pc110_logf = fopen(lf, "w")))
            setvbuf(pc110_logf, NULL, _IOFBF, 1 << 20); /* flushed on close */

    dev->upper = (uint8_t *) malloc(PC110_FLASH_SIZE);
    memcpy(dev->upper, rom, PC110_FLASH_SIZE);
    dev->smram = smram_add();
    smram_set_separate_smram(1);

    /* 86Box's BIOS mappings read rom[]; the flash is a device of its own
       (writable through its command set), on the slot bus at C0000-FFFFF
       (where the shadow registers send it) and at the top of memory. */
    mem_mapping_disable(&bios_mapping);
    mem_mapping_disable(&bios_high_mapping);
    mem_mapping_add(&dev->flash_high, 0xfffe0000, 0x20000,
                    pc110_flash_high_read, NULL, NULL, pc110_flash_high_write, NULL, NULL,
                    NULL, MEM_MAPPING_EXTERNAL | MEM_MAPPING_ROM | MEM_MAPPING_ROMCS, dev);
    for (int i = 0; i < 4; i++) {
        pc110_seg_t *s = &dev->seg[i];
        s->dev  = dev;
        s->base = 0xc0000 + (i << 16);
        mem_mapping_add(&s->mapping, s->base, 0x10000,
                        pc110_upper_read, pc110_upper_readw, pc110_upper_readl,
                        pc110_upper_write, pc110_upper_writew, pc110_upper_writel,
                        NULL, MEM_MAPPING_EXTERNAL | MEM_MAPPING_ROM | MEM_MAPPING_ROMCS, s);
    }

    /* Optional font ROM (read-only window; writes are ignored, which the
       DOS/V $FONT.SYS probe relies on). */
    f = rom_fopen("roms/machines/ibmpc110/pc110_font.bin", "rb");
    if (f) {
        dev->font = (uint8_t *) malloc(PC110_FONT_SIZE);
        if (fread(dev->font, 1, PC110_FONT_SIZE, f) != PC110_FONT_SIZE)
            memset(dev->font, 0xff, PC110_FONT_SIZE);
        fclose(f);
        mem_mapping_add(&dev->font_mapping, 0xde000, 0x2000,
                        pc110_font_read, NULL, NULL, NULL, NULL, NULL,
                        NULL, MEM_MAPPING_EXTERNAL, dev);
    }

    io_sethandler(0x0022, 0x0004, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x0700, 0x0008, pc110_ibu_read, pc110_ibu_readw, pc110_ibu_readl, NULL, NULL, NULL, dev);
    io_sethandler(0x0074, 0x0001, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x0076, 0x0001, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x0094, 0x0001, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x0098, 0x0001, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x00ec, 0x0002, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x00f9, 0x0001, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x00fb, 0x0001, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x0100, 0x0008, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x0190, 0x0002, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x0302, 0x0002, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x03e0, 0x0002, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x1160, 0x0004, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x15e0, 0x0008, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    /* the other two places the MemoPad port can be put (BOWMAN 24h/25h) */
    io_sethandler(0x25e0, 0x0003, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x35e0, 0x0003, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x15ea, 0x0002, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0x35ea, 0x0002, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0xc023, 0x0001, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0xf023, 0x0001, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);
    io_sethandler(0xfc23, 0x0001, pc110_read, NULL, NULL, pc110_write, NULL, NULL, dev);

    pc110_reset(dev);

    return dev;
}

static void
pc110_close(void *priv)
{
    pc110_t *dev = (pc110_t *) priv;

    if (pc110_logf)
        fflush(pc110_logf);

    io_trace_hook = NULL;
    pic_raise_hook = NULL;
    cpu_smm_uncached = 0;
    cpu_clk_div      = 1;
    sound_set_pc_speaker_filter(NULL, NULL);
    machine_control_hook = NULL;
    f65535_ldev_hook = NULL;
    timer_disable(&dev->pm_timer);
    timer_disable(&dev->smi_tick);
    timer_disable(&dev->stat_timer);
    timer_disable(&dev->ui_timer);
    pc110_power_state = 2;
    timer_disable(&dev->lid_timer);
    timer_disable(&dev->apwr_warn);
    smram_del(dev->smram);
    if (dev->flash_dirty)
        pc110_flash_save(dev->upper);
    free(dev->font);
    free(dev->upper);
    pc110_dev = NULL;
    free(dev);
}

extern const device_t pc110_mcu_device;

const device_t pc110_chipset_device = {
    .name          = "IBM PC110 (VL82C420 + system glue)",
    .internal_name = "pc110_chipset",
    .flags         = 0,
    .local         = 0,
    .init          = pc110_init,
    .close         = pc110_close,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};

/* ---- CMOS defaults --------------------------------------------------------- */

/* CRC used by the BIOS for the extended CMOS block (F000:573F): bytes
   42h..42h+[42h] are covered, the result is stored at 40h (high), 41h. */
static uint16_t
pc110_cmos_crc(const uint8_t *c, int start, int end)
{
    uint16_t dx = 0xffff;
    uint16_t ax = 0x0000;

#define ROL16(v, n) ((uint16_t) (((v) << (n)) | ((v) >> (16 - (n)))))
#define ROR16(v, n) ((uint16_t) (((v) >> (n)) | ((v) << (16 - (n)))))
    for (int r = start; r != end; r = (r + 1) & 0x7f) {
        ax = (ax & 0xff00) | c[r];
        dx ^= (uint16_t) ((ax & 0xff) << 8);     /* xor dh, al */
        ax = (ax & 0xff00) | (dx >> 8);           /* mov al, dh */
        ax = ROL16(ax, 4);
        dx ^= ax;
        ax = ROL16(ax, 1);
        dx = (uint16_t) ((dx << 8) | (dx >> 8)); /* xchg dl, dh */
        dx ^= ax;
        ax = ROR16(ax, 4);
        ax &= 0xffe0;                             /* and al, 0E0h */
        dx ^= ax;
        ax = ROR16(ax, 1);
        dx ^= (uint16_t) ((ax & 0xff) << 8);     /* xor dh, al */
    }
#undef ROL16
#undef ROR16
    return dx;
}

/* The BIOS's own CMOS defaults: the table it writes back after a checksum
   error, served by its SMM handler (SMI 83FEh). In the flash image: a
   pointer table at 2A015h (words, 0 = end), each record at 29000h + pointer
   = [count][first index][data...]. The original has 10h-2Dh, 42h-61h,
   62h-7Fh, 8Fh-DFh and E0h-FFh (bios_addmenu/CMOS_DEFAULTS.md). Read from
   the loaded image, so a patched BIOS gets its own defaults. */
static int
pc110_cmos_rom_defaults(uint8_t *c, int size)
{
    uint32_t p = 0x2a015;
    int      n = 0;

    for (int k = 0; k < 16; k++, p += 2) {
        uint16_t ptr = rom[p] | (rom[p + 1] << 8);
        uint32_t rec = 0x29000 + ptr;

        if (!ptr)
            break;
        if ((rec + 2) > PC110_FLASH_SIZE)
            return 0;
        for (int i = 0; i < rom[rec]; i++) {
            int idx = rom[rec + 1] + i;
            if ((idx < size) && ((rec + 2 + i) < PC110_FLASH_SIZE))
                c[idx] = rom[rec + 2 + i];
        }
        n++;
    }
    return n;
}

/* A fresh NVR gets what a PC110 that has been set up holds: the BIOS's
   defaults from its own table (above), plus what the BIOS and the setup
   work out (checksum, CRCs, the RTC status, memory and disk configuration).
   Without this, POST logs 161/162/163 and falls back to floppy-only booting,
   as the real machine does with a dead battery. (A dead-battery CMOS can
   still be tested: write an NVR file filled with FFh.) */
/* The internal flash disk: SanDisk's flash chipset (controller U42, flash
   U41; schematic sheets 23-24), master on the IDE bus. It is part of the
   machine, so it is not one of the configured hard disks: its image is
   ibmpc110_flashdisk.img in the NVR folder, created blank when missing, and it
   answers IDENTIFY DEVICE with the real board's data (IDENT.COM,
   2026-12-10): "SunDisk SDP3B-4", firmware "Rev 1.20", 123 cylinders,
   2 heads, 32 sectors (7872 sectors, 3.84 MB), multiple 1, LBA, no DMA.
   Words 128-146 are the vendor's own (the serial number again). */
#define PC110_FLASH_CYL  123
#define PC110_FLASH_HEAD 2
#define PC110_FLASH_SPT  32

static const uint16_t pc110_flash_identify[256] = {
    0x848a, 0x007b, 0x0000, 0x0002, 0x0000, 0x0240, 0x0020, 0x0000,
    0x1ec0, 0x0000, 0x2020, 0x2020, 0x2020, 0x2020, 0x204d, 0x5a58,
    0x3030, 0x3032, 0x3736, 0x3334, 0x0002, 0x0002, 0x0004, 0x5265,
    0x7620, 0x312e, 0x3230, 0x5375, 0x6e44, 0x6973, 0x6b20, 0x5344,
    0x5033, 0x422d, 0x3420, 0x2020, 0x2020, 0x2020, 0x2020, 0x2020,
    0x2020, 0x2020, 0x2020, 0x2020, 0x2020, 0x2020, 0x2020, 0x0001,
    0x0000, 0x0200, 0x0000, 0x0001, 0x0000, 0x0001, 0x007b, 0x0002,
    0x0020, 0x1ec0, 0x0000, 0x0100, 0x1ec0, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x2020,
    0x2020, 0x2020, 0x2020, 0x2020, 0x2020, 0x204d, 0x5a58, 0x3030,
    0x3032, 0x3736, 0x3334, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
};

static void
pc110_flash_disk(void)
{
    hard_disk_t *hd    = &hdd[HDD_FIXED_SLOT];
    const long   bytes = (long) PC110_FLASH_CYL * PC110_FLASH_HEAD * PC110_FLASH_SPT * 512;
    FILE        *f;

    memset(hd, 0x00, sizeof(hard_disk_t));
    snprintf(hd->fn, sizeof(hd->fn), "%s", nvr_path("ibmpc110_flashdisk.img"));

    /* a blank flash disk the first time (unformatted, as a new chip) */
    f = plat_fopen(hd->fn, "rb");
    if (f == NULL) {
        f = plat_fopen(hd->fn, "wb");
        if (f != NULL) {
            if (fseek(f, bytes - 1, SEEK_SET) == 0)
                fputc(0x00, f);
        }
    }
    if (f != NULL)
        fclose(f);

    hd->bus_type    = HDD_BUS_IDE;
    hd->bus_mode    = 1; /* PIO only */
    hd->ide_channel = 0;
    hd->tracks      = PC110_FLASH_CYL;
    hd->hpc         = PC110_FLASH_HEAD;
    hd->spt         = PC110_FLASH_SPT;
    hd->identify    = pc110_flash_identify;
}

static void
pc110_cmos_defaults(nvr_t *nvr)
{
    uint8_t *c   = nvr->regs;
    int      hd0 = 1; /* the internal flash disk */
    uint32_t ext;
    uint32_t above16;
    uint16_t sum = 0;

    ext     = (mem_size > 1024) ? (mem_size - 1024) : 0;
    above16 = (mem_size > 16384) ? ((mem_size - 16384) / 64) : 0;

    memset(&c[0x0e], 0x00, nvr->size - 0x0e);
    if (!pc110_cmos_rom_defaults(c, nvr->size))
        pc110_log("PC110: no CMOS default table in this BIOS image (2A015h)\n");

    /* RTC (DS12887): 32.768 kHz divider, 24-hour mode, battery good (VRT) */
    c[0x0a] = 0x26;
    c[0x0b] = 0x02;
    c[0x0d] = 0x80;
    /* configuration the BIOS/setup would have stored: the hard disk on the
       primary master (the table always says type F0h/7Fh), and the memory
       size (the table has 0; POST checks it against its own count) */
    c[0x12] = hd0 ? 0xf0 : 0x00;
    c[0x19] = hd0 ? 0x7f : 0x00;
    c[0x17] = ext & 0xff;
    c[0x18] = ext >> 8;
    c[0x30] = ext & 0xff;
    c[0x31] = ext >> 8;
    c[0x32] = 0x19; /* century */
    c[0x34] = above16 & 0xff;
    c[0x35] = above16 >> 8;
    /* 7Ah: F0h or 33h on a machine that has been through setup (the BIOS
       writes 33h; checked with the second bank at F000:3A56h); the table's
       00h makes POST treat the CMOS as invalid and reload the defaults */
    c[0x7a] = 0x33;
    if (nvr->size >= 0x100) {
        /* second bank 80h-8Eh is not in the table: as read from a running
           PC110 */
        static const uint8_t bank2_lo[0x0d] = {
            0x00, 0xbb, 0x80, 0x00, 0xff, 0xff, 0xff, 0xff, /* 80-87 */
            0xff, 0xff, 0xff, 0xff, 0xff                    /* 88-8C */
        };
        uint16_t crc;

        memcpy(&c[0x80], bank2_lo, sizeof(bank2_lo));
        /* 8Fh = length of the CRC-protected block (8Fh + length); its CRC
           goes to 8Dh/8Eh as 40h/41h does for 42h (checked at F000:3AC8h) */
        crc     = pc110_cmos_crc(&c[0x80], 0x0f, (0x0f + c[0x8f] + 1) & 0x7f);
        c[0x8d] = crc >> 8;
        c[0x8e] = crc & 0xff;
    }
    for (int i = 0x10; i <= 0x2d; i++)
        sum += c[i];
    c[0x2e] = sum >> 8;
    c[0x2f] = sum & 0xff;
    /* CRC of the extended block (42h + length) */
    {
        uint16_t crc = pc110_cmos_crc(c, 0x42, (0x42 + c[0x42] + 1) & 0x7f);
        c[0x40] = crc >> 8;
        c[0x41] = crc & 0xff;
    }
    nvr->is_new = 0;
}

/* ---- the flash's contents across runs ---------------------------------------
   The flash chip keeps what XPATCH.EXE or a flasher programs into it. The
   array goes to the NVR folder as <machine>_flash.bin (a plain 256 KiB
   image, as the chip holds it) with <machine>_flash.src next to it: the
   fingerprint of the BIOS file it grew from. A saved array is used only
   while that BIOS file is the same; choosing another BIOS file starts from
   that file again. */
static uint32_t pc110_rom_fp; /* fingerprint of the BIOS file as loaded */

static uint32_t
pc110_fingerprint(const uint8_t *p, uint32_t n)
{
    uint32_t h = 0x811c9dc5; /* FNV-1a */

    for (uint32_t i = 0; i < n; i++)
        h = (h ^ p[i]) * 0x01000193;
    return h;
}

static void
pc110_flash_name(char *buf, size_t n, const char *ext)
{
    snprintf(buf, n, "%s_flash.%s", machine_get_internal_name(), ext);
}

/* after the BIOS file is in rom[]: replace it with the saved array */
static void
pc110_flash_load(void)
{
    char     fn[256];
    FILE    *f;
    unsigned fp = 0;
    uint8_t *buf;

    pc110_rom_fp = pc110_fingerprint(rom, PC110_FLASH_SIZE);

    pc110_flash_name(fn, sizeof(fn), "src");
    if (!(f = nvr_fopen(fn, "r")))
        return;
    if (fscanf(f, "%x", &fp) != 1)
        fp = ~pc110_rom_fp;
    fclose(f);
    if (fp != pc110_rom_fp) {
        pc110_log("PC110: saved flash is from another BIOS file, not used\n");
        return;
    }

    pc110_flash_name(fn, sizeof(fn), "bin");
    if (!(f = nvr_fopen(fn, "rb")))
        return;
    buf = (uint8_t *) malloc(PC110_FLASH_SIZE);
    if (fread(buf, 1, PC110_FLASH_SIZE, f) == PC110_FLASH_SIZE) {
        memcpy(rom, buf, PC110_FLASH_SIZE);
        pc110_log("PC110: flash contents from %s\n", fn);
    }
    free(buf);
    fclose(f);
}

static void
pc110_flash_save(const uint8_t *array)
{
    char  fn[256];
    FILE *f;

    pc110_flash_name(fn, sizeof(fn), "bin");
    if (!(f = nvr_fopen(fn, "wb"))) {
        warning("Unable to open %s for writing, please make sure your NVR folder is writable\n", fn);
        return;
    }
    fwrite(array, 1, PC110_FLASH_SIZE, f);
    fclose(f);

    pc110_flash_name(fn, sizeof(fn), "src");
    if ((f = nvr_fopen(fn, "w"))) {
        fprintf(f, "%08X\n", pc110_rom_fp);
        fclose(f);
    }
}

/* ---- machine --------------------------------------------------------------- */

int
machine_at_pc110_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/ibmpc110/pc110bios.bin",
                           0x000c0000, PC110_FLASH_SIZE, 0);

    if (bios_only || !ret)
        return ret;

    /* the flash as it was left (before POST and the CMOS defaults read it) */
    pc110_flash_load();

    machine_at_common_init(model);

    {
        nvr_t *nvr = (nvr_t *) device_get_priv(&nvr_at_device);
        if (nvr && nvr->is_new)
            pc110_cmos_defaults(nvr);
    }

    /* Keyboard controller: the real M38813 firmware (and the power MCU it
       talks to) when the ROMs are present, otherwise 86Box's generic 8042. */
    if (device_available(&pc110_mcu_device))
        device_add(&pc110_mcu_device);
    else
        device_add_params(&kbc_at_device, (void *) KBC_VEN_IBM);
    device_add(&port_92_device);

    /* Super I/O: SMC FDC37C665 (FDC, two 16550 UARTs, parallel port; config
       at 3F0h/3F1h, entered with 55h 55h). The BIOS SMM handler moves the
       parallel port through CR1 (3BCh/378h/278h) and the Easy-Setup system
       board test (DEV 9) checks each address; COM1 gets a loopback test. */
    /* The IDE chip selects (IDE_nCS0/1) come from the FDC37C665's nHDCS0/1
       (schematic sheet 20), so the IDE ports follow its CR0 bit 0: POST
       (F000:3DF1) turns it off when no drive answers at 1F1h. */
    pc110_flash_disk();
    device_add(&ide_isa_device);
    /* Its DRV2/nADRx/PINTR2 pin goes to IRQ5 (sheet 20): with CR3 bits 7
       and 2 set the parallel port's interrupt is IRQ5. The SMM sets bit 7
       when the parallel setting (virtual register A2h bits 6-4) is 6
       (3800:60CD); otherwise CR3 = 64h and the interrupt is IRQ7.
       CR3 = 64h is the normal floppy mode, where the TDR (3F3h) drives
       only bits 1-0. Measured on the real PC110 (TDRCFG/TDRBUS, CR3 =
       64h, CR6 = FFh, CR7 = 00h): 3F3h reads 80h while DOR motor 0 is on
       and drive 0 or 1 is selected, F0h otherwise (motor off, or drive
       2/3), steady over time and whatever port was read before it.
       POST reads bit 5 while it detects drive 0 with the motor on
       (F000:CA23 -> EBDA E7h bit 0, F000:CD9A): 80h gives E7h = 10h and
       CMOS 10h = 40h as on the real machine. 86Box's 20h made it type 2
       (5.25-inch, F000:50F0), for which INT 13h AH=08h reports no drive
       type and Windows 95's HSFLOP failed (Code 10). CRE (chip
       revision) reads 82h, as the FDC37C665IR data sheet says. */
    device_add_params(&fdc37c6xx_device, (void *) (FDC37C665 | FDC37C6XX_IDE_PRI | FDC37C6XX_PINTR2(5) | FDC37C6XX_TDR_PC110 | FDC37C6XX_665IR));
    /* Internal modem on UART 1 (a minimal Hayes AT responder) */
    device_add(&pc110_modem_device);

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));

    /* ES488 + YM3812 (sheet 21); BOWMAN routes its IRQ/DMA, PLUTO its AEN */
    if (sound_card_current[0] == SOUND_INTERNAL)
        device_add(machine_get_snd_device(machine));

    device_add(&pc110_chipset_device);

    return ret;
}
