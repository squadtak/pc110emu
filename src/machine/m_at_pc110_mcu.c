/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          IBM PC110 keyboard controller (Mitsubishi M38813, MELPS 740) and
 *          power-management MCU (M38223), running their original firmware.
 *
 *          Wiring (IBM 36H0723 mainboard schematic, recreated by A. Byagowi,
 *          cleaned up by T. Ohara):
 *            KBC  DBB0 = ports 60h/64h (OBF -> IRQ1 / IRQ12)
 *                 DBB1 = ports 15E8h/15ECh (KBIO#, decoded by PLUTO)
 *                 key matrix: columns P0/P1 (active low), rows on P3
 *                 UART P50/P51 <-> PMCU P44/P45, handshakes P2 <-> PMCU P2/P3
 *            PMCU P0 data bus and strobes to the BOWMAN ASIC.
 *
 *          The on-chip peripheral register layout (ports, timers, UART,
 *          interrupt request/control registers, data bus buffers) is
 *          inferred from the firmware; see vm/MCU_NOTES.md.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <86box/86box.h>
#include "cpu.h"
#include <86box/timer.h>
#include <86box/io.h>
#include <86box/device.h>
#include <86box/mem.h>
#include <86box/rom.h>
#include <86box/pic.h>
#include <86box/keyboard.h>
#include <86box/mouse.h>
#include <86box/plat.h>
#include <86box/sound.h>
#include <86box/plat_unused.h>
#include <86box/machine.h>
#include "m740_core.h"
#include <86box/pc110.h>

extern void pc110_kbc_event(void); /* m_at_pc110.c: KBC P27 -> BOWMAN -> SMI */
extern int  pc110_ac_present(void); /* m_at_pc110.c: VIN_AC_DET */
extern int  pc110_power_good(void); /* m_at_pc110.c: bPWRGD1# (inverted) */
extern int  pc110_sw5v_on(void);    /* m_at_pc110.c: +5V_SW */
extern void pc110_pmcu_pwron_req(void);  /* m_at_pc110.c: PMCU P55 -> U32A */
extern void pc110_pmcu_resume_req(void); /* m_at_pc110.c: PMCU P57 -> BOWMAN */
extern void pc110_supply_tick(double dt); /* m_at_pc110.c: main power, resume battery */
extern void pc110_ink_strobe(uint8_t val); /* m_at_pc110.c: BOWMAN MemoPad port */
extern int  pc110_ink_enabled(void);

#define MCU_KBC  0
#define MCU_PMCU 1

#define MCU_HZ       2000000 /* KBC internal clock (phi): 4 MHz XIN / 2 */
/* PMCU (M38223E4HP, U6, sheet 3): crystal X1, printed "245757" and
   "24.5757MHz" on the schematic. The 3822 runs at 8 MHz at most, so it is
   read as 2.4576 MHz (a standard baud-rate crystal). It fits the firmware:
   Timer Y, loaded with 95FFh at reset (E71Dh table), then underflows every
   38400 x 16 / 2.4576 MHz = 0.25 s exactly, the firmware counts 4 of them
   for its one-second flag ($A2, $95 bit 7, D915h); the UART (BRG 1Fh,
   f(XIN)/4) runs at 1200 baud. */
#define PMCU_XIN     2457600
#define SLICE_US     100     /* run both MCUs in 100 us slices */

typedef struct pc110_mcu_t {
    int      kind;
    m740_t   cpu;
    uint8_t  mem[0x10000];
    uint16_t rom_base;
    int      present;

    /* timers: internal counters for 20h-27h (KBC) */
    uint8_t  cnt[8];
    uint32_t tdiv; /* phi/16 divider */
    double   budget; /* phi cycles owed to this MCU (carried over slices) */

    /* timers of the 3822 (PMCU): X and Y (16 bit), 1, 2, 3 (8 bit) */
    uint16_t tx, ty, txl, tyl;  /* counters and latches */
    uint8_t  t1, t2, t3, t1l, t2l, t3l;
    uint8_t  rlo_x, rlo_y;      /* low bytes held when the high byte is read */
    uint32_t xdiv;              /* XIN cycles towards the next f(XIN)/16 */

    /* UART */
    uint8_t rb, rb_full;
    uint8_t tb, tb_full; /* transmit buffer: holds the next byte while one shifts */
    uint8_t tsr, tx_busy; /* transmit shift register, shifting */
    int     tx_us_left;
    uint8_t rx_irq_bit, tx_irq_bit;
    struct pc110_mcu_t *peer;

    /* data bus buffers (KBC) */
    uint8_t dbb_in[2], dbb_out[2], dbb_sts[2];

    /* A/D (PMCU) */
    uint8_t adc[8];
    int     ad_cyc; /* cycles left in the conversion in progress, 0 = none */

    struct pc110_kbc_t *dev;
} pc110_mcu_t;

static void mcu_uart_load(pc110_mcu_t *m);

/* the power MCU over a power-off, and its supply (see pc110_mcu_reset_dev) */
static pc110_mcu_t *pc110_pmcu_kept;
static int          pc110_stby_dead; /* +5V_STBY gone: the power MCU stopped */

/* Internal pointing device: a PS/2 mouse on the KBC's P40 (data) and P41
   (clock). Both lines are open drain: the level is the AND of the KBC's
   drive (its P4 latch) and the device's. */
typedef struct pc110_pd_t {
    uint8_t  clk, dat;     /* device drive, 1 = released */
    int      state;        /* PD_IDLE, PD_TX, PD_RX, PD_ACK */
    int      phase;        /* within a bit: 0 = setup, 1 = clock low, 2 = clock high */
    int      bit;
    uint16_t frame;
    double   t;            /* us spent in the current phase */
    double   idle_us;      /* us the bus has been free */
    uint8_t  q[64];
    int      qh, qt;
    uint8_t  last, expect;
    uint8_t  enabled, remote, rate, res, scale;
    uint8_t  pwr;    /* +5V_PH on (KBC P52 = POINTHEAD_PWREN low) */
    double   bat_us; /* power-on self test still running, us */
    /* the panel window's stick: motion not yet sent, in counts */
    double   tp_x, tp_y;
    uint64_t tp_tsc; /* when tp_x/tp_y were last advanced */
    int      tp_b;   /* button lines last sent */
} pc110_pd_t;

typedef struct pc110_kbc_t {
    pc110_mcu_t kbc, pmcu;
    pc110_pd_t  pd;
    pc_timer_t  timer;
    uint8_t     keys[16]; /* pressed keys: bit r of keys[c] = row r (0-7) of column c */
    uint8_t     irq1, irq12;
    uint8_t     last_host_cmd;
    double      frac;
    uint32_t    dbg_ticks;
    int         p27_evt; /* slices until the P27 (SCRLKLED#) SMI is delivered */
    void       *bz_src;   /* the KBC buzzer's sound source */
    double      bz_phase; /* its square wave, in half periods */
    double      bz_hz;    /* the tone sounding, 0 = none */
    const int  *bz_clock; /* the source's position in its block */
    int         bz_pos;   /* samples rendered into bz_buf */
    int         bz_count; /* samples of the tone sounding (for the log) */
    int32_t     bz_buf[MUSICBUFLEN];
} pc110_kbc_t;

static void pc110_buzzer_update(pc110_kbc_t *dev);

static FILE *mcu_logf = NULL;

static void
mcu_log(const char *fmt, ...)
{
    va_list ap;

    if (!mcu_logf)
        return;
    va_start(ap, fmt);
    vfprintf(mcu_logf, fmt, ap);
    va_end(ap);
}

/* ---- key matrix -------------------------------------------------------------
   Column c: 0-7 = P00-P07, 8-15 = P10-P17. Row r = P3 bit r.
   Layout supplied for the PC110 internal (Japanese) keyboard, checked
   against the KBC firmware's own make-code table (kbc.bin E1A4h, index
   column * 8 + row).
   Fn is key 5Fh (column 11, row 7; no make code, the firmware handles it
   at C5FEh), a key a PC keyboard lacks: the right Alt and the Windows /
   menu keys press it. The machine's own right Alt (column 13, row 7, make
   code 38h like the left one) is then left without a host key; the left
   Alt does the same. */
typedef struct {
    uint16_t scan; /* 86Box scan code (set 1, 0x100 = E0 prefix) */
    uint8_t  col, row;
} key_pos_t;

#define C0(n) (n)
#define C1(n) (8 + (n))
static const key_pos_t key_map[] = {
    /* row P32 */
    { 0x017, C0(5), 2 }, { 0x019, C0(7), 2 }, { 0x07d, C1(0), 2 },
    { 0x018, C0(6), 2 }, { 0x016, C0(4), 2 }, { 0x013, C0(3), 2 }, { 0x012, C0(2), 2 },
    { 0x046, C1(5), 2 }, { 0x010, C0(0), 2 }, { 0x011, C0(1), 2 },
    /* row P34 */
    { 0x14d, C1(1), 7 }, { 0x025, C0(5), 4 }, { 0x027, C0(7), 4 }, { 0x026, C0(6), 4 },
    { 0x024, C0(4), 4 }, { 0x021, C0(3), 4 }, { 0x020, C0(2), 4 }, { 0x01e, C0(0), 4 },
    { 0x01f, C0(1), 4 },
    /* row P36 */
    { 0x036, C1(6), 6 }, { 0x033, C0(5), 6 }, { 0x02b, C0(7), 6 }, { 0x01c, C1(0), 6 },
    { 0x11c, C1(0), 6 }, { 0x034, C0(6), 6 }, { 0x032, C0(4), 6 }, { 0x02f, C0(3), 6 },
    { 0x100, C1(4), 6 }, { 0x045, C1(4), 6 }, { 0x02e, C0(2), 6 }, { 0x11d, C1(7), 6 }, { 0x02c, C0(0), 6 },
    { 0x02d, C0(1), 6 },
    /* row P37 */
    { 0x073, C0(5), 7 }, { 0x035, C0(7), 7 }, { 0x135, C0(7), 7 }, { 0x150, C1(2), 7 },
    { 0x039, C1(0), 7 }, { 0x070, C0(6), 7 }, { 0x031, C0(4), 7 }, { 0x030, C0(3), 7 },
    { 0x14b, C1(4), 7 }, { 0x15c, C1(3), 7 }, { 0x15d, C1(3), 7 }, { 0x138, C1(3), 7 },
    { 0x07b, C0(0), 7 },
    /* row P35 */
    { 0x040, C0(5), 5 }, { 0x028, C0(7), 5 }, { 0x037, C1(4), 2 }, { 0x03f, C1(0), 5 },
    { 0x079, C0(6), 5 }, { 0x023, C0(4), 5 }, { 0x022, C0(3), 5 }, { 0x148, C1(4), 5 },
    { 0x03e, C0(2), 5 }, { 0x038, C1(5), 5 }, { 0x001, C0(0), 5 }, { 0x056, C0(1), 5 },
    /* row P33 */
    { 0x02a, C1(6), 3 }, { 0x01b, C0(5), 3 }, { 0x01a, C0(7), 3 }, { 0x00e, C1(0), 3 }, { 0x041, C0(6), 3 },
    { 0x015, C0(4), 3 }, { 0x014, C0(3), 3 }, { 0x03d, C0(2), 3 }, { 0x00f, C0(0), 3 },
    { 0x03a, C0(1), 3 },
    /* row P31 */
    { 0x058, C1(1), 1 }, { 0x009, C0(5), 1 }, { 0x00b, C0(7), 1 }, { 0x057, C1(2), 1 },
    { 0x044, C1(0), 1 }, { 0x00a, C0(6), 1 }, { 0x008, C0(4), 1 }, { 0x005, C0(3), 1 },
    { 0x14f, C1(4), 1 }, { 0x004, C0(2), 1 }, { 0x151, C1(3), 1 }, { 0x137, C1(5), 1 },
    { 0x054, C1(4), 3 }, { 0x002, C0(0), 1 }, { 0x003, C0(1), 1 },
    /* row P30 */
    { 0x152, C1(1), 0 }, { 0x00c, C0(7), 0 }, { 0x04a, C0(7), 0 }, { 0x00d, C0(5), 0 },
    { 0x04e, C0(5), 0 }, { 0x153, C1(2), 0 }, { 0x043, C1(0), 0 }, { 0x042, C0(6), 0 },
    { 0x007, C0(4), 0 }, { 0x006, C0(3), 0 }, { 0x147, C1(4), 0 }, { 0x03c, C0(2), 0 },
    { 0x149, C1(3), 0 }, { 0x01d, C1(7), 0 }, { 0x029, C0(0), 0 }, { 0x03b, C0(1), 0 },
};

static void
pc110_kbd_input(uint16_t scan, int down, void *priv)
{
    pc110_kbc_t *dev = (pc110_kbc_t *) priv;

    for (unsigned i = 0; i < sizeof(key_map) / sizeof(key_map[0]); i++) {
        if (key_map[i].scan == (scan & 0x1ff)) {
            if (down)
                dev->keys[key_map[i].col] |= (1 << key_map[i].row);
            else
                dev->keys[key_map[i].col] &= ~(1 << key_map[i].row);
            mcu_log("KEY %03X %s -> col %d row %d\n", scan, down ? "down" : "up", key_map[i].col, key_map[i].row);
            return;
        }
    }
    mcu_log("KEY %03X %s unmapped\n", scan, down ? "down" : "up");
}

/* ---- ports ------------------------------------------------------------------ */

static inline uint8_t
port_latch(pc110_mcu_t *m, int n)
{
    return m->mem[n * 2];
}

static inline uint8_t
port_dir(pc110_mcu_t *m, int n)
{
    return m->mem[n * 2 + 1];
}

/* Level seen on the pins of port n of the other chip's output. */
static uint8_t
port_out_level(pc110_mcu_t *m, int n)
{
    return (port_latch(m, n) & port_dir(m, n)) | (uint8_t) ~port_dir(m, n);
}

static uint8_t
port_pins(pc110_mcu_t *m, int n)
{
    pc110_kbc_t *dev  = m->dev;
    uint8_t      pins = 0xff;

    if (m->kind == MCU_KBC) {
        if (n == 3) {
            /* rows: low when a pressed key's column is driven low */
            uint16_t cols = (uint16_t) (~port_out_level(m, 0) & 0xff) |
                            (uint16_t) ((~port_out_level(m, 1) & 0xff) << 8);
            uint8_t rows = 0;
            for (int c = 0; c < 16; c++)
                if (cols & (1 << c))
                    rows |= dev->keys[c];
            pins = ~rows;
        } else if (n == 2) {
            /* P20-P22 <- PMCU P22, P23, P27; P23 <- VIN_AC_DET (schematic,
               KBC sheet; 1 = on AC, as the firmware saw it so far) */
            uint8_t p2 = port_out_level(&dev->pmcu, 2);
            pins       = 0xf0 | ((p2 >> 2) & 1) | (((p2 >> 3) & 1) << 1) | (((p2 >> 7) & 1) << 2) |
                         (pc110_ac_present() ? 0x08 : 0x00);
        }
    } else {
        if (n == 3) {
            /* the KBC's lock LEDs (active low, KBC D53Fh: P24 Scroll, P25
               Num, P26 Caps) through the level translator (sheet 16):
               P35 <- KBC P24, P36 <- KBC P26, P37 <- KBC P25 (schematic
               nets KB-MCU_28/26/27). The firmware copies P37/P36/P35 to the
               status LCD 0044h bits 4/5/6 (D1EBh), so bit 4 = Num,
               bit 5 = Caps, bit 6 = Scroll. */
            uint8_t p2 = port_out_level(&dev->kbc, 2);
            pins       = 0x1f | (((p2 >> 4) & 1) << 5) | (((p2 >> 6) & 1) << 6) | (((p2 >> 5) & 1) << 7);
        } else if (n == 4) {
            /* P40 = PSU_EXT_DEV_DETSWITCH: taken as 0 (see P71).
               P41 = IO4 from BOWMAN (P-MCU_23, sheet 10), active low: 0 =
               the MemoPad on (CDE0h "BBC 1,$08" goes to the turn-on path
               CE08h), from the host's control port (pc110_ink_enabled) */
            pins = 0xfc | (pc110_ink_enabled() ? 0x00 : 0x02);
        } else if (n == 5) {
            /* P51 = +5V_SW through R39 (47k pull-up, sheet 3): 0 once the
               switched 5 V is gone, i.e. powered off (it stays up while
               suspended, when only bPWRGD1# drops). The power-state check
               CD77h moves "on" or "suspended" to "off" ($50 = 20h, state 1
               E877h / 3) on P51 = 0, and "off" back to "on" (state 4) on
               P51 = 1. */
            pins = pc110_sw5v_on() ? 0xff : 0xfd;
        } else if (n == 7) {
            /* P70 = bPWRGD1# (power good, active low), P71 = PSU_VIN_AC_DET.
               Taken as 0 = on AC: the firmware sets "on battery" ($6D bit 0,
               E7FCh and CDA8h) when P40 or P71 is 1 and the AC input on AN7
               is low, and the status LCD then shows the battery instead of
               "AC" while running on AC, which the manual's table does not
               (hwnotes/photos/status_lcd_manual_table.png). The KBC's
               VIN_AC_DET (KBC P23, 1 = on AC) is another net.
               P70 is 1 while the main power is down: the power-state check
               CD77h then moves "on" ($50 = 80h) to "suspended" (state 0,
               E843h: $50 = 40h), and back to "on" when it is 0 again
               (state 2, E8B0h). In "suspended" the LCD shows the battery
               and the time in turn (D497h, $50 bit 6, unless _@LCD set
               $C6). */
            pins = 0xfc | (pc110_ac_present() ? 0x00 : 0x02) | (pc110_power_good() ? 0x00 : 0x01);
        }
    }
    return pins;
}

/* ---- the PC110 panel window: TrackPoint stick and click buttons -----------------
   Pointing head (schematic sheet 18): a uPD17137A MCU reads the stick's strain
   gauges (ADC0-3) and the two button lines J5_3/J5_4, and talks to the KBC
   (POINTHEAD_MCU_SI/SO). The four buttons on the machine (blue = left, green =
   right, on both sides of the MemoPad) are two lines: the right-hand pair are
   copies of the left-hand pair. The MCU's firmware is not dumped; it is
   modelled as a PS/2 mouse (below) whose motion comes from the stick force,
   and the host mouse is added on top.
   Set from the UI thread (single ints), read on the CPU thread. */
/* debugging: PC110_PMCU_TRACE=addr,addr,... (hex) counts how often the PMCU
   executes each address; the counts go to the PC110_MCU_LOG file at exit */
static int      pmcu_trace_n;
static uint16_t pmcu_trace_pc[16];
static uint32_t pmcu_trace_cnt[16];

extern double cpuclock; /* the CPU clock in Hz (86box.c; declared in video.h) */

static uint8_t pc110_bat_adc(int ch); /* the battery pack, below */
static void    mcu_req(pc110_mcu_t *m, int reg, int bit);
static pc110_kbc_t *pc110_mcu_cur;
static void    pc110_bat_tick(double dt);

static volatile int pc110_tp_fx;      /* stick force, -1000..1000 (right) */
static volatile int pc110_tp_fy;      /* stick force, -1000..1000 (down) */
static volatile int pc110_tp_buttons; /* bit 0 = left line, bit 1 = right line */

/* ---- the MemoPad ---------------------------------------------------------------
   A resistive pad (schematic sheet 19) read by the PMCU: P17 =
   MEMOPAD_PWR_ENABLE (0 = on, CE1Eh), P10-P13 = GND_EN/BIAS_EN of the two
   layers, AN6 and AN5 the two readings. The firmware takes eight samples of
   AN6 and then of AN5 (D849h, D862h, 40 times a second), keeps AN6 as $CE
   and the inverse of AN5 as $CF, and treats a reading outside 05h-E3h as
   "pen up" (D8B1h). The driver INKDRV.COM takes $CE as x and $CF as y, and
   its default calibration (no data in CMOS 68h-6Fh) is x 0-F9h, y 0-81h,
   which has the pad's own shape (about 1.9 : 1).
   Modelled: pen up = both readings 00h; pen down = x from 06h at the left
   to E2h at the right on AN6, and y from 1Ch at the top to 9Ch at the
   bottom as $CF (AN5 = FFh - y, E3h-63h: the range check is made on AN5
   before the inversion, so $CF can only be 1Ch-FAh; 80h steps as in the
   default calibration). The real ranges and the corner the firmware calls
   (0, 0) are not measured; INKDRV /C calibrates them away. The bias and
   ground drive pins are not checked, only the power. */
static volatile int pc110_pad_down;
static volatile int pc110_pad_x, pc110_pad_y; /* 0-1000 */

static uint8_t
pc110_pad_adc(pc110_mcu_t *m, int ch)
{
    if (!pc110_pad_down || (port_out_level(m, 1) & 0x80))
        return 0x00;
    if (ch == 6)
        return (uint8_t) (0x06 + (0xe2 - 0x06) * pc110_pad_x / 1000);
    return (uint8_t) (0xff - (0x1c + 0x80 * pc110_pad_y / 1000));
}

void
pc110_ui_memopad(int down, int x, int y)
{
    pc110_pad_x    = (x < 0) ? 0 : ((x > 1000) ? 1000 : x);
    pc110_pad_y    = (y < 0) ? 0 : ((y > 1000) ? 1000 : y);
    pc110_pad_down = !!down;
}

/* BOWMAN's side of the MemoPad port (m_at_pc110.c) */
int
pc110_pmcu_io2(void)
{
    /* P14 = IO2: high while the pad is on */
    return pc110_mcu_cur ? !!(port_out_level(&pc110_mcu_cur->pmcu, 1) & 0x10) : 0;
}

void
pc110_pmcu_int1(void)
{
    /* IO3 -> P43/INT1 (falling edge, INTEDGE bit 1 = 0): request "next byte" */
    if (pc110_mcu_cur)
        mcu_req(&pc110_mcu_cur->pmcu, 0, 1);
}

void
pc110_ui_trackpoint(int fx, int fy)
{
    pc110_tp_fx = (fx < -1000) ? -1000 : ((fx > 1000) ? 1000 : fx);
    pc110_tp_fy = (fy < -1000) ? -1000 : ((fy > 1000) ? 1000 : fy);
}

void
pc110_ui_buttons(int mask)
{
    pc110_tp_buttons = mask & 3;
}

int
pc110_ui_get_buttons(void)
{
    return pc110_tp_buttons;
}

/* Pointer speed for a stick force, counts per second: nothing below a small
   dead band, then rising with the square of the force (a TrackPoint-like
   transfer curve; the real one is in the uPD17137A firmware). */
static double
tp_speed(int f)
{
    double r = (f < 0 ? -f : f) / 1000.0;
    double v;

    if (r < 0.05)
        return 0.0;
    v = 900.0 * r * r;
    return (f < 0) ? -v : v;
}

/* Advance the stick motion to now. */
static void
tp_advance(pc110_pd_t *pd)
{
    uint64_t now = tsc;
    double   dt  = (pd->tp_tsc && (now > pd->tp_tsc)) ? ((double) (now - pd->tp_tsc) / cpuclock) : 0.0;

    pd->tp_tsc = now;
    if (dt > 0.1)
        dt = 0.1;
    pd->tp_x += tp_speed(pc110_tp_fx) * dt;
    pd->tp_y += tp_speed(pc110_tp_fy) * dt;
}

/* ---- internal pointing device (PS/2 mouse on P40/P41) ---------------------------
   The KBC firmware bit-bangs PS/2 itself (send CD55h, receive CDB5h): it holds
   the clock low between transfers, releases it to let the device send, and
   requests a host-to-device transfer by pulling data low and releasing the
   clock. The device generates every clock pulse. */
enum { PD_IDLE, PD_TX, PD_RX, PD_ACK };
#define PD_HALF_US  40.0 /* half a clock period (~12.5 kHz) */
#define PD_SETUP_US 10.0
#define PD_START_US 60.0 /* bus free time before the device starts sending */
/* Power-on self test before AA 00: the uPD17137's firmware is not dumped, so
   the PS/2 figure is taken (BAT done 300-500 ms after power-on). Assumed. */
#define PD_BAT_US   500000.0

static void
pd_queue(pc110_pd_t *pd, uint8_t v)
{
    if (((pd->qt + 1) & 63) != pd->qh) {
        pd->q[pd->qt] = v;
        pd->qt        = (pd->qt + 1) & 63;
    }
}

static void
pd_defaults(pc110_pd_t *pd)
{
    pd->enabled = pd->remote = pd->scale = 0;
    pd->rate    = 100;
    pd->res     = 2;
}

static void
pd_packet(pc110_pd_t *pd)
{
    int dx, dy, ox, oy;
    int tx, ty;
    int b = (mouse_get_buttons_ex() & 0x03) | pc110_tp_buttons;

    mouse_subtract_coords(&dx, &dy, &ox, &oy, -256, 255, 1, 0);
    /* the stick: whole counts, the rest stays for the next packet; PS/2 y
       is up, the panel's force is down */
    tp_advance(pd);
    tx = (int) pd->tp_x;
    ty = (int) pd->tp_y;
    pd->tp_x -= tx;
    pd->tp_y -= ty;

    dx += tx;
    dy -= ty;
    if (dx < -256) {
        dx = -256;
        ox = 1;
    } else if (dx > 255) {
        dx = 255;
        ox = 1;
    }
    if (dy < -256) {
        dy = -256;
        oy = 1;
    } else if (dy > 255) {
        dy = 255;
        oy = 1;
    }
    pd->tp_b = pc110_tp_buttons;
    pd_queue(pd, 0x08 | (oy << 7) | (ox << 6) | ((dy & 0x100) >> 3) | ((dx & 0x100) >> 4) | b);
    pd_queue(pd, dx & 0xff);
    pd_queue(pd, dy & 0xff);
}

/* A byte from the KBC. */
static void
pd_command(pc110_pd_t *pd, uint8_t v)
{
    mcu_log("PD <- %02X\n", v);
    pd->qh = pd->qt; /* a command discards pending output */
    if (pd->expect) {
        if (pd->expect == 0xf3)
            pd->rate = v;
        else if (pd->expect == 0xe8)
            pd->res = v;
        pd->expect = 0;
        pd_queue(pd, 0xfa);
        return;
    }
    switch (v) {
        case 0xff: /* reset */
            pd_defaults(pd);
            pd_queue(pd, 0xfa);
            pd_queue(pd, 0xaa);
            pd_queue(pd, 0x00);
            break;
        case 0xfe: /* resend */
            pd_queue(pd, pd->last);
            break;
        case 0xf6: /* set defaults */
            pd_defaults(pd);
            pd_queue(pd, 0xfa);
            break;
        case 0xf5:
            pd->enabled = 0;
            pd_queue(pd, 0xfa);
            break;
        case 0xf4:
            pd->enabled = 1;
            pd_queue(pd, 0xfa);
            break;
        case 0xf3: /* sample rate */
        case 0xe8: /* resolution */
            pd->expect = v;
            pd_queue(pd, 0xfa);
            break;
        case 0xf2: /* identify: standard mouse */
            pd_queue(pd, 0xfa);
            pd_queue(pd, 0x00);
            break;
        case 0xf0: /* remote mode */
            pd->remote = 1;
            pd_queue(pd, 0xfa);
            break;
        case 0xea: /* stream mode */
            pd->remote = 0;
            pd_queue(pd, 0xfa);
            break;
        case 0xe6:
        case 0xe7:
            pd->scale = (v == 0xe7);
            pd_queue(pd, 0xfa);
            break;
        case 0xe9: /* status */
            pd_queue(pd, 0xfa);
            pd_queue(pd, (pd->remote << 6) | (pd->enabled << 5) | (pd->scale << 4) |
                             ((((mouse_get_buttons_ex() | pc110_tp_buttons) & 1) << 2) |
                              (((mouse_get_buttons_ex() | pc110_tp_buttons) & 2) >> 1)));
            pd_queue(pd, pd->res);
            pd_queue(pd, pd->rate);
            break;
        case 0xeb: /* read data */
            pd_queue(pd, 0xfa);
            pd_packet(pd);
            break;
        case 0xee: /* echo */
            pd_queue(pd, 0xee);
            break;
        case 0xec: /* reset wrap mode */
            pd_queue(pd, 0xfa);
            break;
        default:
            pd_queue(pd, 0xfe);
            break;
    }
}

static int
pd_poll(void *priv)
{
    pc110_pd_t *pd   = &((pc110_kbc_t *) priv)->pd;
    int         ready = pd->enabled && !pd->remote && (pd->qh == pd->qt);
    int         cond  = ready && (mouse_capture || mouse_automation) && mouse_state_changed();

    /* the panel window's stick and buttons send packets of their own */
    tp_advance(pd);
    if (!cond && ready && ((pc110_tp_buttons != pd->tp_b) || (pd->tp_x >= 1.0) || (pd->tp_x <= -1.0) ||
                           (pd->tp_y >= 1.0) || (pd->tp_y <= -1.0)))
        cond = 1;
    if (cond)
        pd_packet(pd);
    return !cond;
}

/* Advance the device by dt microseconds of KBC time. */
static void
pd_step(pc110_kbc_t *dev, double dt)
{
    pc110_pd_t *pd   = &dev->pd;
    uint8_t     host = port_out_level(&dev->kbc, 4);
    int         hclk = (host >> 1) & 1;
    int         hdat = host & 1;

    /* The pointing head's power (schematic sheets 16-18): KBC P52 =
       POINTHEAD_PWREN -> level translator U7 -> Q8 (PNP), 0 = +5V_PH on.
       The firmware keeps it 0 while running and 1 in suspend (P5 = F3h /
       FFh). Unpowered, the device forgets everything, and its lines go low:
       their pull-ups (R203, R198) are on +5V_PH too. Powered again, it runs
       its self test and sends AA 00, as any PS/2 device does. */
    if (port_out_level(&dev->kbc, 5) & 0x04) {
        if (pd->pwr)
            mcu_log("PD power off\n");
        pd->pwr     = 0;
        pd->state   = PD_IDLE;
        pd->qh      = pd->qt;
        pd->expect  = 0;
        pd->idle_us = 0;
        pd_defaults(pd);
        pd->clk = pd->dat = 0;
        return;
    }
    if (!pd->pwr) {
        mcu_log("PD power on\n");
        pd->pwr    = 1;
        pd->bat_us = PD_BAT_US;
    }
    if (pd->bat_us > 0.0) {
        /* self test: lines released, nothing heard or sent */
        pd->clk = pd->dat = 1;
        pd->bat_us -= dt;
        if (pd->bat_us > 0.0)
            return;
        pd_queue(pd, 0xaa);
        pd_queue(pd, 0x00);
    }

    switch (pd->state) {
        case PD_IDLE:
            pd->clk = pd->dat = 1;
            if (!hclk) { /* inhibited */
                pd->idle_us = 0;
                break;
            }
            if (!hdat) { /* request to send: the KBC has a byte for us */
                pd->state = PD_RX;
                pd->phase = 0;
                pd->bit   = 0;
                pd->frame = 0;
                pd->t     = 0;
                break;
            }
            pd->idle_us += dt;
            if ((pd->qh != pd->qt) && (pd->idle_us >= PD_START_US)) {
                uint8_t v = pd->q[pd->qh];
                int     p = 1;
                for (int i = 0; i < 8; i++)
                    p ^= (v >> i) & 1;
                pd->frame = (uint16_t) ((v << 1) | (p << 9) | (1 << 10)); /* start 0 */
                pd->state = PD_TX;
                pd->phase = 0;
                pd->bit   = 0;
                pd->t     = 0;
            }
            break;

        case PD_TX:
            pd->t += dt;
            if (pd->phase == 0) {
                pd->dat = (pd->frame >> pd->bit) & 1;
                if (pd->t >= PD_SETUP_US) {
                    pd->phase = 1;
                    pd->t     = 0;
                    pd->clk   = 0;
                }
            } else if (pd->phase == 1) {
                if (pd->t >= PD_HALF_US) {
                    pd->phase = 2;
                    pd->t     = 0;
                    pd->clk   = 1;
                }
            } else {
                if (!hclk && (pd->bit < 10)) { /* the KBC took the bus back: retry later */
                    pd->state = PD_IDLE;
                    pd->clk = pd->dat = 1;
                    pd->idle_us = 0;
                    break;
                }
                if (pd->t >= PD_HALF_US) {
                    if (++pd->bit >= 11) {
                        pd->last    = pd->q[pd->qh];
                        mcu_log("PD -> %02X\n", pd->last);
                        pd->qh      = (pd->qh + 1) & 63;
                        pd->state   = PD_IDLE;
                        pd->idle_us = 0;
                        pd->dat     = 1;
                    } else {
                        pd->phase = 0;
                        pd->t     = 0;
                    }
                }
            }
            break;

        case PD_RX:
            /* the KBC changes data while the clock is low; it is sampled
               on the rising edge: d0-d7, parity, stop */
            pd->t += dt;
            if (pd->phase == 0) {
                if (pd->t >= PD_SETUP_US) {
                    pd->phase = 1;
                    pd->t     = 0;
                    pd->clk   = 0;
                }
            } else if (pd->phase == 1) {
                if (pd->t >= PD_HALF_US) {
                    pd->phase = 2;
                    pd->t     = 0;
                    pd->clk   = 1;
                    pd->frame |= (uint16_t) (hdat << pd->bit);
                }
            } else if (pd->t >= PD_HALF_US) {
                if (++pd->bit >= 10) {
                    pd->state = PD_ACK;
                    pd->phase = 0;
                    pd->t     = 0;
                    pd->dat   = 0;
                } else {
                    pd->phase = 1;
                    pd->t     = 0;
                    pd->clk   = 0;
                }
            }
            break;

        case PD_ACK:
            pd->t += dt;
            if (pd->phase == 0 && pd->t >= PD_SETUP_US) {
                pd->phase = 1;
                pd->t     = 0;
                pd->clk   = 0;
            } else if (pd->phase == 1 && pd->t >= PD_HALF_US) {
                pd->phase = 2;
                pd->t     = 0;
                pd->clk   = 1;
            } else if (pd->phase == 2 && pd->t >= PD_HALF_US) {
                pd->dat     = 1;
                pd->state   = PD_IDLE;
                pd->idle_us = 0;
                pd_command(pd, pd->frame & 0xff);
            }
            break;
    }
}

/* ---- interrupts ---------------------------------------------------------------- */

static void
mcu_req(pc110_mcu_t *m, int reg, int bit)
{
    m->mem[0x3c + reg] |= (1 << bit);
}

static uint16_t
mcu_irq_ack(void *priv)
{
    pc110_mcu_t *m = (pc110_mcu_t *) priv;

    for (int b = 0; b < 8; b++)
        if (m->mem[0x3c] & m->mem[0x3e] & (1 << b)) {
            m->mem[0x3c] &= ~(1 << b);
            return 0xfffa - 2 * b;
        }
    for (int b = 0; b < 8; b++)
        if (m->mem[0x3d] & m->mem[0x3f] & (1 << b)) {
            m->mem[0x3d] &= ~(1 << b);
            return 0xffea - 2 * b;
        }
    return 0;
}

static int
mcu_irq_pending(void *priv)
{
    pc110_mcu_t *m = (pc110_mcu_t *) priv;

    return (m->mem[0x3c] & m->mem[0x3e]) || (m->mem[0x3d] & m->mem[0x3f]);
}

/* ---- host side of the data bus buffers ------------------------------------------ */

static void
kbc_update_irqs(pc110_kbc_t *dev)
{
    /* DBB0's OBF reaches the host on pin P44/OBF00 (IRQ1) or P45/OBF01
       (IRQ12). The firmware picks the pin with $2A bit 0 (0 = OBF00,
       1 = OBF01) and enables each pin from the host's command byte
       (bit 0 -> $2A bit 4, bit 1 -> $2A bit 3; output routines C386h and
       C3B6h), so with IRQ12 disabled an aux reply raises no interrupt. */
    pc110_mcu_t *m     = &dev->kbc;
    int          obf   = m->dbb_sts[0] & 0x01;
    uint8_t      ctl   = m->mem[0x2a];
    uint8_t      irq1  = obf && !(ctl & 0x01) && (ctl & 0x10);
    uint8_t      irq12 = obf && (ctl & 0x01) && (ctl & 0x08);

    if (irq1 != dev->irq1) {
        if (irq1)
            picint(1 << 1);
        else
            picintc(1 << 1);
        dev->irq1 = irq1;
    }
    if (irq12 != dev->irq12) {
        if (irq12)
            picint(1 << 12);
        else
            picintc(1 << 12);
        dev->irq12 = irq12;
    }
}

/* One character on the KBC <-> PMCU link, in us, from the sender's own
   settings (M38223 datasheet, "SERIAL I/O", Fig. 29): SIO1CON bit 0 = BRG
   count source (0 f(XIN), 1 f(XIN)/4), BRG = divide by n+1, 16 clocks a
   bit; UARTCON bit 0 = 7 data bits, bit 1 = parity, bit 3 = 2 stop bits;
   plus the start bit. The PMCU (2.4576 MHz, BRG 1Fh, /4, 8N1) sends at
   1200 baud; the KBC (4 MHz, /4) takes its BRG from a host command
   (E103h: 68h >> n, less 1; n = 1 gives 1202 baud). 8N1 at 1200 baud is
   8.3 ms a character (it was a flat 1 ms, and the PMCU's status frames
   overran the KBC's receiver while it had interrupts off). */
static int
mcu_uart_byte_us(pc110_mcu_t *m)
{
    const double xin  = (m->kind == MCU_KBC) ? 4000000.0 : (double) PMCU_XIN;
    const double f    = xin / ((m->mem[0x1a] & 0x01) ? 4.0 : 1.0);
    const double baud = f / ((m->mem[0x1c] + 1) * 16.0);
    const uint8_t u   = m->mem[0x1b];
    const int    bits = 1 + ((u & 0x01) ? 7 : 8) + ((u & 0x02) ? 1 : 0) + ((u & 0x08) ? 2 : 1);

    return (int) (bits * 1000000.0 / baud + 0.5);
}

/* ---- PMCU timers (M38223 datasheet, "TIMERS", Figs. 21-24, 41) --------------
   20h/21h Timer X low/high, 22h/23h Timer Y low/high, 24h-26h Timers 1-3,
   27h TXM, 28h TYM, 29h T123M. All count down; at 00h the next count pulse
   reloads the latch and sets the request bit (Timer X = IREQ1 bit 4,
   Timer Y = bit 5, Timer 2 = bit 6, Timer 3 = bit 7, Timer 1 = IREQ2
   bit 2). The count source is f(XIN)/16 (high- and middle-speed mode).
   - TXM: b0 write control (1 = write the latch only), b1-b3 real time port,
     b5-b4 mode (00 timer, 01 pulse output on CNTR0, 10 event counter,
     11 pulse width measurement), b6 CNTR0 edge, b7 stop.
   - TYM: b5-b4 mode (00 timer, 01 period measurement, 10 event counter,
     11 HL pulse width), b6 CNTR1 edge, b7 stop; b3-b0 read 0.
   - T123M: b0/b1 TOUT, b2 Timer 2 write control, b3 Timer 2 source,
     b4 Timer 3 source (0 = Timer 1 underflow, 1 = f(XIN)/16), b5 Timer 1
     source (0 = f(XIN)/16, 1 = f(XCIN)); b7-b6 read 0.
   16-bit timers: the low byte is written first, the high byte then loads
   the counter; the high byte is read first, holding the low byte.
   CNTR0/CNTR1 and XCIN are not connected to anything that toggles here
   (P54/P55 are ports, P70/P71 are AC/power-good inputs), so the event
   counter and measurement modes and the f(XCIN) source never count. */
static uint8_t
pmcu_timer_read(pc110_mcu_t *m, uint16_t a)
{
    switch (a) {
        case 0x20:
            return m->rlo_x;
        case 0x21:
            m->rlo_x = m->tx & 0xff;
            return m->tx >> 8;
        case 0x22:
            return m->rlo_y;
        case 0x23:
            m->rlo_y = m->ty & 0xff;
            return m->ty >> 8;
        case 0x24:
            return m->t1;
        case 0x25:
            return m->t2;
        case 0x26:
            return m->t3;
        case 0x28:
            return m->mem[a] & 0xf0;
        case 0x29:
            return m->mem[a] & 0x3f;
        default:
            return m->mem[a];
    }
}

static void
pmcu_timer_write(pc110_mcu_t *m, uint16_t a, uint8_t v)
{
    switch (a) {
        case 0x20:
            m->txl = (m->txl & 0xff00) | v;
            break;
        case 0x21:
            m->txl = (m->txl & 0x00ff) | (v << 8);
            if (!(m->mem[0x27] & 0x01))
                m->tx = m->txl;
            break;
        case 0x22:
            m->tyl = (m->tyl & 0xff00) | v;
            break;
        case 0x23:
            m->tyl = (m->tyl & 0x00ff) | (v << 8);
            m->ty  = m->tyl;
            break;
        case 0x24:
            m->t1 = m->t1l = v;
            break;
        case 0x25:
            m->t2l = v;
            if (!(m->mem[0x29] & 0x04))
                m->t2 = v;
            break;
        case 0x26:
            m->t3 = m->t3l = v;
            break;
        default:
            break;
    }
    m->mem[a] = v;
}

/* one f(XIN)/16 count pulse */
static void
pmcu_timer_pulse(pc110_mcu_t *m)
{
    const uint8_t txm = m->mem[0x27], tym = m->mem[0x28], t123m = m->mem[0x29];
    int           t1uf = 0;

    if (!(txm & 0x80) && !(txm & 0x20)) { /* timer / pulse output mode */
        if (m->tx-- == 0) {
            m->tx = m->txl;
            mcu_req(m, 0, 4);
        }
    }
    if (!(tym & 0x80) && ((tym & 0x30) != 0x20)) { /* not event counter */
        if (m->ty-- == 0) {
            m->ty = m->tyl;
            mcu_req(m, 0, 5);
        }
    }
    if (!(t123m & 0x20)) {
        if (m->t1-- == 0) {
            m->t1 = m->t1l;
            mcu_req(m, 1, 2);
            t1uf = 1;
        }
    }
    if ((t123m & 0x08) || t1uf) {
        if (m->t2-- == 0) {
            m->t2 = m->t2l;
            mcu_req(m, 0, 6);
        }
    }
    if ((t123m & 0x10) || t1uf) {
        if (m->t3-- == 0) {
            m->t3 = m->t3l;
            mcu_req(m, 0, 7);
        }
    }
}

/* XIN cycles per internal clock (phi) cycle: CPUM bit 6 = 0 high-speed
   (f(XIN)/2), 1 middle-speed (f(XIN)/8, the state after reset) */
static int
pmcu_xin_per_phi(pc110_mcu_t *m)
{
    return (m->mem[0x3b] & 0x40) ? 8 : 2;
}

static void
pmcu_reset_sfr(pc110_mcu_t *m)
{
    /* Fig. 41, initial status after reset */
    m->tx = m->txl = 0xffff;
    m->ty = m->tyl = 0xffff;
    m->t1 = m->t1l = 0xff;
    m->t2 = m->t2l = 0x01;
    m->t3 = m->t3l = 0xff;
    m->rlo_x = m->rlo_y = 0xff;
    m->xdiv          = 0;
    m->mem[0x16]     = 0x0b; /* PULLA */
    m->mem[0x1b]     = 0xe0; /* UARTCON */
    m->mem[0x34]     = 0x08; /* ADCON: no conversion running */
    m->mem[0x3b]     = 0x48; /* CPUM: middle-speed */
}

/* ---- SFR access -------------------------------------------------------------------- */

static uint8_t
mcu_read(void *priv, uint16_t a)
{
    pc110_mcu_t *m = (pc110_mcu_t *) priv;

    if (a >= 0x40)
        return m->mem[a];

    switch (a) {
        case 0x00: case 0x02: case 0x04: case 0x06:
        case 0x08: case 0x0a: case 0x0c: case 0x0e:
            {
                int n = a >> 1;
                return (port_latch(m, n) & port_dir(m, n)) | (port_pins(m, n) & ~port_dir(m, n));
            }
        case 0x18:
            m->rb_full = 0;
            return m->rb;
        case 0x19:
            /* bit 0 = TBE (transmit buffer empty), bit 1 = RBF, bit 2 = TSC
               (transmit shift complete) */
            return 0x80 | (m->tb_full ? 0 : 0x01) | (m->rb_full ? 0x02 : 0) | (m->tx_busy ? 0 : 0x04);
        default:
            break;
    }
    if ((m->kind != MCU_KBC) && (a >= 0x20) && (a <= 0x29))
        return pmcu_timer_read(m, a);
    switch (a) {
        case 0x20: case 0x21: case 0x22: case 0x24:
        case 0x25: case 0x26: case 0x27:
            return m->cnt[a & 7];
        default:
            break;
    }
    if (m->kind == MCU_KBC) {
        switch (a) {
            case 0x28:
            case 0x2b:
                {
                    int ch = (a == 0x2b);
                    m->dbb_sts[ch] &= ~0x02; /* IBF */
                    return m->dbb_in[ch];
                }
            case 0x29:
                return m->dbb_sts[0];
            case 0x2c:
                return m->dbb_sts[1];
            case 0x14:
                /* P4 line levels. P40/P41 also carry the internal pointing
                   device (open drain); the other PS/2 ports have nothing
                   attached and follow the KBC's own drive. */
                {
                    pc110_pd_t *pd = &m->dev->pd;
                    return port_out_level(m, 4) & (0xfc | (pd->clk << 1) | pd->dat);
                }
            default:
                break;
        }
    } else {
        if (a == 0x35) {
            const int ch = m->mem[0x34] & 7;

            /* AN4 = PSU_VIN_AC_MONT_VOLT, AN7 = DOCK_VIN_AC_DET_DIV (the AC
               input, divided; schematic sheet 3). The firmware keeps AN7 in
               $010A (D724h) and takes "AC" when it is 2Ah or more (D09Ah,
               with the dock AC pins P34/P46 pulled up); below that it runs
               "on battery" ($6D bit 0) and the status LCD shows the battery
               or nothing instead of "AC". Levels: not measured. */
            /* AN4 comes through the power supply's switch Q4 (PSU sheet 2:
               VIN_AC x 0.2, buffered by U1), which is on only while
               MONT_VOLT_ENABLE (P53) or CHG_CONT_2 (P21) is high (D3, Q5);
               otherwise the buffer reads 0. The A/D's full scale is VREF =
               4.096 V (LM4040, PSU sheet 4), so the 10.5 V adapter gives
               2.1 V = 83h. */
            if (ch == 4)
                return (pc110_ac_present() && ((port_out_level(m, 5) & 0x08) || (port_out_level(m, 2) & 0x02))) ? 0x83 : 0x00;
            if (ch == 7)
                return pc110_ac_present() ? 0xa0 : 0x00;
            if ((ch == 0) || (ch == 1) || (ch == 3))
                return pc110_bat_adc(ch);
            if ((ch == 5) || (ch == 6))
                return pc110_pad_adc(m, ch);
            return m->adc[ch];
        }
    }
    return m->mem[a];
}

static void
mcu_write(void *priv, uint16_t a, uint8_t v)
{
    pc110_mcu_t *m = (pc110_mcu_t *) priv;

    if (a >= m->rom_base)
        return;
    if (a >= 0x40) {
        m->mem[a] = v;
        return;
    }
    /* the buzzer's tone: P6D, Timer X mode, prescaler X, Timer X */
    if ((m->kind == MCU_KBC) && ((a == 0x0d) || (a == 0x23) || (a == 0x24) || (a == 0x25)))
        pc110_buzzer_update((pc110_kbc_t *) m->dev);

    switch (a) {
        case 0x18:
            /* The transmit buffer is double-buffered (datasheet, UART
               serial I/O): a byte written while another shifts waits in
               the buffer, and TBE comes back as soon as the buffer moves
               to the shift register. The KBC sends a byte per player tick
               (4.2 ms) when TBE = 1, so at 1200 baud it keeps the line
               busy; with TBE only at the end of each byte it sent one per
               3 ticks, and the BIOS's 8-byte commands (resent every
               80 ms) overran its 8-byte queue. */
            mcu_log("%s TX %02X\n", m->kind ? "PMCU" : "KBC ", v);
            m->tb      = v;
            m->tb_full = 1;
            if (!m->tx_busy) {
                m->tx_us_left = 0;
                mcu_uart_load(m);
            }
            return;
        default:
            break;
    }
    if ((m->kind != MCU_KBC) && (a >= 0x20) && (a <= 0x29)) {
        pmcu_timer_write(m, a, v);
        return;
    }
    switch (a) {
        case 0x20: case 0x21: case 0x22: case 0x24:
        case 0x25: case 0x26: case 0x27:
            m->mem[a]    = v;
            m->cnt[a & 7] = v;
            return;
        default:
            break;
    }
    if (m->kind == MCU_KBC) {
        switch (a) {
            case 0x28:
            case 0x2b:
                {
                    int ch = (a == 0x2b);
                    m->dbb_out[ch] = v;
                    m->dbb_sts[ch] |= 0x01; /* OBF */
                    mcu_log("KBC DBB%d OUT %02X sts %02X\n", ch, v, m->dbb_sts[ch]);
                    if (!ch)
                        kbc_update_irqs(m->dev);
                    return;
                }
            case 0x29:
            case 0x2c:
                {
                    int ch = (a == 0x2c);
                    m->dbb_sts[ch] = (m->dbb_sts[ch] & 0x0b) | (v & 0xf4);
                    if (!ch)
                        kbc_update_irqs(m->dev);
                    return;
                }
            case 0x2a: /* DBB control: OBF00/OBF01 pin enables and select */
                m->mem[a] = v;
                kbc_update_irqs(m->dev);
                return;
            default:
                break;
        }
        if ((a == 0x04) || (a == 0x05)) {
            /* P27 = SCRLKLED#, wired to BOWMAN (KB-MCU_SCRLKLED#): the
               firmware pulses it low (D070h) after queueing a byte for
               DBB1, and BOWMAN turns the falling edge into an SMI. */
            uint8_t old = port_out_level(m, 2) & 0x80;
            m->mem[a]   = v;
            if (old && !(port_out_level(m, 2) & 0x80))
                m->dev->p27_evt = 2;
            return;
        }
    } else {
        if (a == 0x34) {
            /* A/D: writing bit 3 = 0 starts a conversion; it ends after the
               conversion time (datasheet: 12.5 us at f(XIN) = 8 MHz, i.e.
               100 XIN cycles; 14 us = 112 in middle-speed mode; counted
               in XIN cycles in mcu_timers), sets bit 3 = done and requests the A/D
               interrupt, IREQ2 bit 6 = vector FFDEh (the firmware's handler
               D612h). The firmware enables ICON2 bit 6 and clears IREQ2
               bit 6 right after starting a conversion (D7CDh), so the
               request must come later. Before (done at once, IREQ2 bit 5)
               the handler never ran and AN0-AN7 never reached the firmware
               ($010A/$010B stayed 00h: "no AC", the LCD blank). */
            m->mem[a] = v;
            if (!(v & 0x08))
                m->ad_cyc = (m->mem[0x3b] & 0x40) ? 112 : 100;
            return;
        }
        /* debug: PMCU port outputs (P0-P8 data/direction) */
        if (mcu_logf && (a < 0x12) && (m->mem[a] != v))
            mcu_log("PMCU port %02X %02X -> %02X (pc=%04X)\n", a, m->mem[a], v, m->cpu.pc);
        if ((a == 0x0a) || (a == 0x0b)) {
            /* the timed start (DA11h): P55 rising = PWRON_REQUEST (U32A
               clocks on it), P57 falling = the wake-up to BOWMAN */
            const uint8_t old = port_out_level(m, 5);
            uint8_t       now;

            m->mem[a] = v;
            now       = port_out_level(m, 5);
            if (!(old & 0x20) && (now & 0x20))
                pc110_pmcu_pwron_req();
            if ((old & 0x80) && !(now & 0x80))
                pc110_pmcu_resume_req();
            return;
        }
        if ((a == 0x02) || (a == 0x03)) {
            /* P15 = IO1 to BOWMAN: low -> high hands it the byte on P0
               (the MemoPad packets, DC6Fh) */
            const uint8_t old = port_out_level(m, 1) & 0x20;

            m->mem[a] = v;
            if (!old && (port_out_level(m, 1) & 0x20))
                pc110_ink_strobe(port_latch(m, 0) & port_dir(m, 0));
            return;
        }
    }
    m->mem[a] = v;
}

/* ---- peripherals ---------------------------------------------------------------------- */

static void
mcu_timers(pc110_mcu_t *m, int ncyc)
{
    if (m->kind != MCU_KBC) {
        const int xin = ncyc * pmcu_xin_per_phi(m);

        if (m->ad_cyc > 0) {
            m->ad_cyc -= xin;
            if (m->ad_cyc <= 0) {
                m->ad_cyc = 0;
                m->mem[0x34] |= 0x08;
                mcu_req(m, 1, 6);
            }
        }
        m->xdiv += xin;
        while (m->xdiv >= 16) {
            m->xdiv -= 16;
            pmcu_timer_pulse(m);
        }
        return;
    }

    if (m->ad_cyc > 0) {
        m->ad_cyc -= ncyc;
        if (m->ad_cyc <= 0) {
            m->ad_cyc = 0;
            m->mem[0x34] |= 0x08;
            mcu_req(m, 1, 6);
        }
    }

    m->tdiv += ncyc;
    /* timer count source f(XIN)/16 = phi/8 (phi = XIN/2) */
    while (m->tdiv >= 8) {
        m->tdiv -= 8;
        /* prescaler 12 -> timer 1, prescaler 12 -> timer 2 */
        if (m->cnt[0]-- == 0) {
            m->cnt[0] = m->mem[0x20];
            if (m->cnt[1]-- == 0) {
                m->cnt[1] = m->mem[0x21];
                mcu_req(m, 0, 6);
            }
            if (m->cnt[2]-- == 0) {
                m->cnt[2] = m->mem[0x22];
                mcu_req(m, 0, 7);
            }
        }
        /* prescaler X -> timer X, prescaler Y -> timer Y */
        if (m->cnt[4]-- == 0) {
            m->cnt[4] = m->mem[0x24];
            if (m->cnt[5]-- == 0) {
                m->cnt[5] = m->mem[0x25];
                mcu_req(m, 0, 4);
            }
        }
        if (m->cnt[6]-- == 0) {
            m->cnt[6] = m->mem[0x26];
            if (m->cnt[7]-- == 0) {
                m->cnt[7] = m->mem[0x27];
                mcu_req(m, 0, 5);
            }
        }
    }
}

/* Move the transmit buffer into the shift register: TBE comes back, and
   with TIC = 0 (SIO control bit 3) the transmit interrupt is requested */
static void
mcu_uart_load(pc110_mcu_t *m)
{
    m->tsr     = m->tb;
    m->tb_full = 0;
    m->tx_busy = 1;
    m->tx_us_left += mcu_uart_byte_us(m); /* keeps the last byte's overshoot */
    if (!(m->mem[0x1a] & 0x08) && (m->tx_irq_bit != 0xff))
        mcu_req(m, 0, m->tx_irq_bit);
}

static void
mcu_uart(pc110_mcu_t *m, int us)
{
    uint8_t sent;

    if (!m->tx_busy)
        return;
    m->tx_us_left -= us;
    if (m->tx_us_left > 0)
        return;
    sent       = m->tsr;
    m->tx_busy = 0;
    if (m->tb_full)
        mcu_uart_load(m);
    else if ((m->mem[0x1a] & 0x08) && (m->tx_irq_bit != 0xff))
        mcu_req(m, 0, m->tx_irq_bit); /* TIC = 1: interrupt at shift complete */
    if (m->peer && m->peer->present) {
        if (mcu_logf && m->peer->rb_full)
            mcu_log("%s rx overrun: %02X lost (pc=%04X I=%d waiting=%d)\n", m->peer->kind ? "PMCU" : "KBC ",
                    m->peer->rb, m->peer->cpu.pc, !!(m->peer->cpu.p & M740_F_I), m->peer->cpu.waiting);
        m->peer->rb      = sent;
        m->peer->rb_full = 1;
        mcu_req(m->peer, 0, m->peer->rx_irq_bit);
    }
}

static void
mcu_run(pc110_mcu_t *m, double ncyc)
{
    if (!m->present)
        return;
    /* the cycles an instruction runs past the slice are owed by the next */
    m->budget += ncyc;
    while (m->budget > 0) {
        if (mcu_logf) {
            /* debug: keep a PC history and dump it once if the CPU runs
               outside both RAM and ROM */
            static uint32_t hist[2][64];
            static uint8_t  hpos[2], dumped[2];
            int             k = (m->kind == MCU_KBC) ? 0 : 1;
            uint16_t        pc = m->cpu.pc;
            hist[k][hpos[k]++ & 63] = pc | ((uint32_t) m->cpu.s << 16) | ((uint32_t) m->cpu.a << 24);
            if (!dumped[k] && pc >= 0x400 && pc < m->rom_base) {
                dumped[k] = 1;
                mcu_log("%s left ROM at %04X; history (pc s a):\n", k ? "PMCU" : "KBC", pc);
                for (int i = 0; i < 64; i++) {
                    uint32_t h = hist[k][(uint8_t) (hpos[k] + i) & 63];
                    mcu_log("  %04X s=%02X a=%02X\n", h & 0xffff, (h >> 16) & 0xff, h >> 24);
                }
                mcu_log("  stack:");
                for (int i = m->cpu.s + 1; i <= m->cpu.s + 8; i++)
                    mcu_log(" %02X", m->mem[0x100 + (i & 0xff)]);
                mcu_log("\n");
            }
        }
        if (pmcu_trace_n && (m->kind != MCU_KBC))
            for (int i = 0; i < pmcu_trace_n; i++)
                if (m->cpu.pc == pmcu_trace_pc[i])
                    pmcu_trace_cnt[i]++;
        int c = m740_step(&m->cpu);
        mcu_timers(m, c);
        if (m->kind == MCU_KBC)
            pd_step(m->dev, c * (1000000.0 / MCU_HZ));
        m->budget -= c;
    }
}

static void
pc110_mcu_tick(void *priv)
{
    pc110_kbc_t *dev = (pc110_kbc_t *) priv;
    mcu_run(&dev->kbc, (double) MCU_HZ * SLICE_US / 1000000.0);
    if (!pc110_stby_dead)
        mcu_run(&dev->pmcu, (double) PMCU_XIN / pmcu_xin_per_phi(&dev->pmcu) * SLICE_US / 1000000.0);
    mcu_uart(&dev->kbc, SLICE_US);
    mcu_uart(&dev->pmcu, SLICE_US);
    /* The MCUs run in SLICE_US bursts; an SMI raised at once would let the
       SMM handler poll DBB1 while the KBC is still frozen inside the
       command that pulsed P27 (real SMI entry and ISA I/O take far longer
       than the few KBC instructions left), so deliver it a slice later. */
    if (dev->p27_evt && !--dev->p27_evt)
        pc110_kbc_event();
    pc110_bat_tick(SLICE_US / 1000000.0);
    pc110_supply_tick(SLICE_US / 1000000.0);
    if (mcu_logf && !(++dev->dbg_ticks % 1000))
        mcu_log("PC kbc=%04X%s 3C=%02X sts0=%02X | pmcu=%04X%s 50=%02X 3C=%02X 3D=%02X 3E=%02X 3F=%02X 1A=%02X rbf=%d I=%d\n",
                dev->kbc.cpu.pc, dev->kbc.cpu.waiting ? "(wit)" : "", dev->kbc.mem[0x3c], dev->kbc.dbb_sts[0],
                dev->pmcu.cpu.pc, dev->pmcu.cpu.waiting ? "(wit)" : "", dev->pmcu.mem[0x50], dev->pmcu.mem[0x3c], dev->pmcu.mem[0x3d], dev->pmcu.mem[0x3e], dev->pmcu.mem[0x3f], dev->pmcu.mem[0x1a], dev->pmcu.rb_full, !!(dev->pmcu.cpu.p & M740_F_I));
    timer_on_auto(&dev->timer, SLICE_US);
}

/* ---- host I/O -------------------------------------------------------------------------- */

static uint8_t
pc110_kbc_host_read(uint16_t port, void *priv)
{
    pc110_kbc_t *dev = (pc110_kbc_t *) priv;
    pc110_mcu_t *m   = &dev->kbc;
    int          ch  = (port >= 0x1000);
    int          cmd = (port & 4) != 0;
    uint8_t      ret;

    if (cmd)
        ret = m->dbb_sts[ch];
    else {
        ret = m->dbb_out[ch];
        m->dbb_sts[ch] &= ~0x01;
        if (!ch)
            kbc_update_irqs(dev);
    }
    return ret;
}

static void
pc110_kbc_host_write(uint16_t port, uint8_t val, void *priv)
{
    pc110_kbc_t *dev = (pc110_kbc_t *) priv;
    pc110_mcu_t *m   = &dev->kbc;
    int          ch  = (port >= 0x1000);
    int          cmd = (port & 4) != 0;

    m->dbb_in[ch] = val;
    m->dbb_sts[ch] |= 0x02; /* IBF */
    if (cmd)
        m->dbb_sts[ch] |= 0x08;
    else
        m->dbb_sts[ch] &= ~0x08;
    mcu_req(m, 0, 0);
    mcu_log("HOST %s %04X <- %02X (kbc pc=%04X 64=%02X sts=%02X)\n", ch ? "DBB1" : "DBB0", port, val, m->cpu.pc, m->mem[0x64], m->dbb_sts[ch]);

    /* A20 gate and CPU reset follow the 8042 command protocol. */
    if (!ch) {
        if (cmd) {
            if ((val & 0xf0) == 0xf0 && !(val & 0x01)) {
                softresetx86_from(SOFT_RESET_KBC);
                cpu_set_edx();
                flushmmucache();
                smbase = 0x00030000;
            } else if (val == 0xdd || val == 0xdf) {
                mem_a20_key = (val == 0xdf) ? 2 : 0;
                mem_a20_recalc();
                flushmmucache();
            }
            dev->last_host_cmd = val;
        } else {
            if (dev->last_host_cmd == 0xd1) {
                mem_a20_key = val & 0x02;
                mem_a20_recalc();
                flushmmucache();
            }
            dev->last_host_cmd = 0;
        }
    }
}

/* ---- device --------------------------------------------------------------------------- */

static int
mcu_load(pc110_mcu_t *m, const char *fn)
{
    FILE *f = rom_fopen(fn, "rb");
    long  n;

    memset(m->mem, 0xff, sizeof(m->mem));
    memset(m->mem, 0x00, 0x8000);
    if (!f)
        return 0;
    n = (long) fread(&m->mem[0x8000], 1, 0x8000, f);
    fclose(f);
    /* the dumps end at FFFDh (the BRK vector at FFFEh is not included) */
    memmove(&m->mem[0xfffe - n], &m->mem[0x8000], n);
    memset(&m->mem[0x8000], 0xff, 0xfffe - n - 0x8000);
    m->rom_base = (uint16_t) (0xfffe - n) & 0xff80;
    return 1;
}

static void
mcu_reset(pc110_mcu_t *m)
{
    memset(m->mem, 0x00, m->rom_base < 0x400 ? m->rom_base : 0x400);
    for (int n = 0; n < 8; n++)
        m->mem[n * 2] = 0xff;
    memset(m->cnt, 0xff, sizeof(m->cnt));
    m->tdiv = 0;
    m->rb_full = m->tb_full = m->tx_busy = 0;
    m->dbb_sts[0] = m->dbb_sts[1] = 0;
    m->budget  = 0;
    m->ad_cyc  = 0;
    if (m->kind != MCU_KBC)
        pmcu_reset_sfr(m);
    m->cpu.read        = mcu_read;
    m->cpu.write       = mcu_write;
    m->cpu.irq_ack     = mcu_irq_ack;
    m->cpu.irq_pending = mcu_irq_pending;
    m->cpu.priv        = m;
    m740_reset(&m->cpu);
}

/* The power MCU runs on +5V_STBY and its RESET (P-MCU_RESET) comes from a
   detector on +5V_STBY (schematic sheet 6, U53), so it runs on through a
   power-off and starts again only when every supply is gone (AC, the
   battery and the resume battery). 86Box rebuilds the machine's devices
   at a power-on (hard reset), so its state is kept here over that. */

/* The device reset (the machine's power-on): the KBC's RESET is KBRESET#,
   from the +3V3 detector (U13), so the KBC starts again; the power MCU
   does not (see above). */
static void
pc110_mcu_reset_dev(void *priv)
{
    pc110_kbc_t *dev = (pc110_kbc_t *) priv;

    mcu_reset(&dev->kbc);
    memset(&dev->pd, 0x00, sizeof(dev->pd));
    dev->pd.clk = dev->pd.dat = 1;
    pd_defaults(&dev->pd);
}

/* ---- the battery -------------------------------------------------------------
   What the PMCU sees of the battery pack (schematic sheet 3): AN3 =
   PSU_BAT_MONT_VOLT (battery voltage), AN0 = discharge current, AN1 = charge
   current, AN2 = J17_4 (pin 4 of J4, the microphone / RTC battery connector,
   sheet 2; R41 10k to VREF): a temperature, by the firmware's use. The
   firmware:
   - AN3 goes to $6A/$71 (D6FBh); $71 >= 2Ah means a battery is there
     (D075h), of type $C7 (73h = 9, else 8; $C7 comes from the SMM, DDEEh).
   - The first capacity ($6E, %) is looked up from the voltage (CFD7h) in a
     table per type (D019h; CF2Ah for type 8, entries "voltage, %, less":
     78h = 0% ... A2h = 100%): the first entry whose voltage + 6 ("CLC /
     SBC #F9h", D000h) is at or above the reading; the result is its % less
     its third byte (0-7).
   - After that the firmware counts the charge itself from the integrated
     currents (AN0 sampled 1024 times a second, D6AAh), and pulls it down
     when the voltage falls (C48Bh, tables C50Dh-C574h, the same curve):
     reading - $F9 at or below the table voltage of the band. $F9 is 6 on
     AC; on battery C57Dh[power] + $FB, power = discharge current x voltage
     / 256 (MUL), C57Dh going from 6 at no load to 0 at full load: the
     table is the curve under load, the reading is higher at light load.
   - It charges only through its own outputs P20 = PSU_CHG_CONT_1 and P21 =
     PSU_CHG_CONT_2 (sheet 3; on at CA8Dh/CAA9h, CB62h, off at CC6Ch), and
     only when it decides to (CA20h: AC, battery type, voltage, $6E < 95%,
     AN2 at or above $F0 and below $ED, by default 53h and B6h (E810h; the
     UART commands 'a' and 'b' change them, E0AFh); from $EE = 9Fh up the
     fast charge is left to type 8 packs; not while the system runs unless
     $C1 bit 4, C9CDh).
   - The currents read 16 mA a step: R26 || R27 (50 mohm) and amplifiers of
     gain 20 (U100C/D) give 1 V/A, against VREF = 4.096 V (PSU sheet 4).
     The count (C2C8h) takes 16 x the mean of 1024 samples (AN0) off a
     16-bit counter each second and drops $6E by 1% each time it runs out,
     refilled from C329h (41000 for type 8): 100% = 4.1 million = 4100 A s
     = 1.14 Ah, the 1200 mAh pack less a margin.
   The pack is modelled as a charge level (%), charged while P20 or P21 is
   driven high and AC is there, run down on battery, at the currents below
   (fixed guesses) against the firmware's 4100 A s, so that its level
   keeps pace with the firmware's count: 2.5 h to run down at 448 mA,
   about 1.1 h to charge on P20 at 1.02 A, 8.9 h on P21 at 128 mA. Its voltage is the type 8 curve at the level plus the
   allowance the firmware expects ($FB taken as 0), so the firmware's own
   model is met (the real pack's curve was never measured). It is the outside world: kept over power cycles
   (static), set by the panel window and "machine battery|charge". */
static int    pc110_bat_present = 1;
static double pc110_bat_level   = 80.0; /* % */

#define PC110_BAT_AS    4100.0 /* the firmware's full pack, A s */
#define PC110_BAT_A     0.016  /* amperes per A/D step */
#define PC110_DISCHG    0x1c   /* 448 mA while running on the battery */
#define PC110_CHG_FAST  0x40   /* 1.02 A on P20 */
#define PC110_CHG_SLOW  0x08   /* 128 mA on P21 */

/* the type 8 table (power.BIN CF2Ah): voltage at each capacity */
static const uint8_t pc110_bat_v[]   = { 0x78, 0x83, 0x8c, 0x8e, 0x90, 0x92, 0x94, 0x95, 0x97, 0x99, 0x9c, 0x9f, 0xa2 };
static const uint8_t pc110_bat_cap[] = { 0, 1, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100 };

/* the allowance by power (power.BIN C57Dh, 1Ch entries) */
static const uint8_t pc110_bat_allow[0x1c] = { 6, 6, 6, 6, 5, 5, 5, 5, 5, 5, 4, 4, 4, 4,
                                                4, 3, 3, 3, 3, 3, 2, 2, 2, 1, 1, 1, 0, 0 };


static uint8_t
pc110_bat_volt(void)
{
    double l = pc110_bat_level;
    double v = pc110_bat_v[sizeof(pc110_bat_v) - 1];
    int    allow, p;

    if (!pc110_bat_present)
        return 0x00;
    for (int i = 1; i < (int) sizeof(pc110_bat_cap); i++)
        if (l <= pc110_bat_cap[i]) {
            double f = (l - pc110_bat_cap[i - 1]) / (pc110_bat_cap[i] - pc110_bat_cap[i - 1]);

            v = pc110_bat_v[i - 1] + f * (pc110_bat_v[i] - pc110_bat_v[i - 1]);
            break;
        }
    if (pc110_ac_present())
        allow = 6;
    else {
        p = (pc110_bat_adc(0) * (int) v) >> 8;
        if (p > 0x1b)
            p = 0x1b;
        allow = pc110_bat_allow[p];
    }
    v += allow;
    return (uint8_t) ((v > 255.0) ? 255.0 : v);
}

/* the charger: 2 = PSU_CHG_CONT_1 (PMCU P20), 1 = PSU_CHG_CONT_2 (P21),
   0 = off; only with AC (it is fed from the AC adapter) */
static int
pc110_bat_charger(void)
{
    uint8_t p2;

    if (!pc110_mcu_cur || !pc110_bat_present || !pc110_ac_present())
        return 0;
    p2 = port_latch(&pc110_mcu_cur->pmcu, 2) & port_dir(&pc110_mcu_cur->pmcu, 2);
    return (p2 & 0x01) ? 2 : ((p2 & 0x02) ? 1 : 0);
}

/* advance the charge by dt seconds */
static void
pc110_bat_tick(double dt)
{
    const int chg = pc110_bat_charger();

    if (!pc110_bat_present)
        return;
    if (pc110_ac_present()) {
        if (chg)
            pc110_bat_level += dt * 100.0 * ((chg == 2) ? PC110_CHG_FAST : PC110_CHG_SLOW) * PC110_BAT_A / PC110_BAT_AS;
    } else
        pc110_bat_level -= dt * 100.0 * PC110_DISCHG * PC110_BAT_A / PC110_BAT_AS;
    if (pc110_bat_level > 100.0)
        pc110_bat_level = 100.0;
    if (pc110_bat_level < 0.0)
        pc110_bat_level = 0.0;
}

/* "no current" */
#define PC110_ADC_ZERO 0x00

static uint8_t
pc110_bat_adc(int ch)
{
    const int ac = pc110_ac_present();

    switch (ch) {
        case 0: /* discharge current */
            return (pc110_bat_present && !ac) ? PC110_DISCHG : PC110_ADC_ZERO;
        case 1: /* charge current */
            if (pc110_bat_level >= 100.0)
                return PC110_ADC_ZERO;
            switch (pc110_bat_charger()) {
                case 2:
                    return PC110_CHG_FAST;
                case 1:
                    return PC110_CHG_SLOW;
                default:
                    return PC110_ADC_ZERO;
            }
        case 3: /* battery voltage */
            return pc110_bat_volt();
        default:
            return 0x00;
    }
}

/* a battery that can still feed VSYS */
int
pc110_bat_has_charge(void)
{
    return pc110_bat_present && (pc110_bat_level > 0.0);
}

/* +5V_STBY comes (1) or goes (0): the power MCU stops without it and
   starts from its reset (P-MCU_RESET, U53) when it is back */
void
pc110_pmcu_standby(int on)
{
    if (!on == !!pc110_stby_dead)
        return;
    pc110_stby_dead = !on;
    if (pc110_mcu_cur) {
        mcu_reset(&pc110_mcu_cur->pmcu);
        mcu_log("power MCU %s (+5V_STBY)\n", on ? "starts again" : "stops");
    }
}

void
pc110_ui_battery(int present, int level)
{
    if (present >= 0)
        pc110_bat_present = !!present;
    if (level >= 0)
        pc110_bat_level = (level > 100) ? 100.0 : level;
}

int
pc110_ui_get_battery(int *level)
{
    if (level)
        *level = (int) (pc110_bat_level + 0.5);
    return pc110_bat_present;
}

/* ---- status LCD -------------------------------------------------------------
   Driven by the PMCU's own LCD controller (M38223, SEG0-31 / COM0-3, schematic
   sheet 3). LM (0039h) bit 3 = display on (the firmware sets it at D1C3h and
   clears bits 4-3 at D1BBh); the display RAM starts at 0040h, one byte per two
   segment pins: bits 3-0 = SEG(2n) COM0-3, bits 7-4 = SEG(2n+1) COM0-3. The
   firmware uses 0040h-0044h (SEG0-9). Read on the CPU thread. */
static pc110_kbc_t *pc110_mcu_cur = NULL;

int
pc110_pmcu_lcd(uint8_t *ram, int n, uint8_t *lm)
{
    if (!pc110_mcu_cur)
        return 0;
    memcpy(ram, &pc110_mcu_cur->pmcu.mem[0x40], n);
    *lm = pc110_mcu_cur->pmcu.mem[0x39];
    return 1;
}

/* debugging: one byte of the PMCU (pmcu = 1) or KBC address space, or -1 */
int
pc110_mcu_peek(int pmcu, int a)
{
    if (!pc110_mcu_cur || (a < 0) || (a > 0xffff))
        return -1;
    return (pmcu ? pc110_mcu_cur->pmcu.mem : pc110_mcu_cur->kbc.mem)[a];
}

static void pc110_buzzer_get_buffer(int32_t *buffer, uint16_t len, void *priv);

static void *
pc110_mcu_init(UNUSED(const device_t *info))
{
    pc110_kbc_t *dev = (pc110_kbc_t *) calloc(1, sizeof(pc110_kbc_t));
    const char  *lf  = getenv("PC110_MCU_LOG");

    pc110_mcu_cur = dev;
    {
        const char *t = getenv("PC110_PMCU_TRACE");

        pmcu_trace_n = 0;
        while (t && *t && (pmcu_trace_n < 16)) {
            char *e;

            pmcu_trace_pc[pmcu_trace_n]    = (uint16_t) strtol(t, &e, 16);
            pmcu_trace_cnt[pmcu_trace_n++] = 0;
            t = (*e == ',') ? e + 1 : NULL;
        }
    }

    if (lf && !mcu_logf)
        if ((mcu_logf = fopen(lf, "w")))
            setvbuf(mcu_logf, NULL, _IOFBF, 1 << 20); /* flushed on close */

    dev->kbc.kind  = MCU_KBC;
    dev->pmcu.kind = MCU_PMCU;
    dev->kbc.dev = dev->pmcu.dev = dev;
    dev->kbc.peer  = &dev->pmcu;
    dev->pmcu.peer = &dev->kbc;
    dev->kbc.rx_irq_bit  = 3;
    dev->kbc.tx_irq_bit  = 0xff;
    dev->pmcu.rx_irq_bit = 2;
    dev->pmcu.tx_irq_bit = 3;
    /* A/D: discharge current, charge current, J17-4 (a temperature: 80h,
       as a 10k thermistor against R41 10k at room temperature, inside the
       firmware's charging window 53h-B5h), battery voltage, AC voltage,
       memo pad x2, dock voltage. Healthy battery on AC. */
    {
        static const uint8_t adc[8] = { 0x10, 0x10, 0x80, 0xc0, 0xd0, 0x80, 0x80, 0x00 };
        memcpy(dev->pmcu.adc, adc, 8);
    }

    dev->kbc.present  = mcu_load(&dev->kbc, "roms/machines/ibmpc110/kbc.bin");
    /* kbc.bin bytes that cannot be what the chip executes (see
       vm/MCU_NOTES.md). Each is corrected in memory only, after checking
       the surrounding bytes; the file is never modified.
       - C400h A2h -> A8h: the scan-code translation reads "LDA xlat,Y /
         ORA $4D / A2 3C 00 4D" = "LDX #3Ch; BRK"; it needs TAY (the caller,
         C37Dh -> C386h, sends Y to the host with STY $28).
       - C110h 00h -> 3Ch: the timer interrupt handler reads "00 75 60 3C C1
         61 20 72 E4" = BRK; the firmware's table-jump idiom (as at D13Dh)
         is "LDM #75h,$60 / LDM #C1h,$61 / JSR $E472". With the BRK the
         handler returns early and the UART link to the power MCU starves. */
    if (dev->kbc.present) {
        /* The dump reads 00h at a number of addresses ending in 0h (00h is
           twice as common there as at any other offset; power.BIN shows no
           such bias). Each entry below is a reachable spot where 00h cannot
           be right; ctx = the dumped bytes from addr on. */
        static const struct {
            uint16_t addr;
            uint8_t  ctx[9];
            uint8_t  nctx, fix;
        } kbc_fix[] = {
            { 0xc400, { 0xa2, 0x3c, 0x00, 0x4d }, 4, 0xa8 },
            { 0xc110, { 0x00, 0x75, 0x60, 0x3c, 0xc1, 0x61, 0x20, 0x72, 0xe4 }, 9, 0x3c },
            /* main loop C1F3h: a byte from a port in aux mode goes to the
               host through the aux output routine C3B6h (keyboard bytes go
               through C37Dh just before) */
            { 0xc200, { 0x00, 0x80, 0xcf, 0x20, 0xe3, 0xca }, 6, 0xc3 }, /* JSR $C3B6 */
            /* Key scan (CB1Bh): after reading the rows it releases P1 with
               LDM #FFh,$02, but P0 with LDM #FFh,$80 (a RAM byte), so column
               P07 stayed low while columns 8-15 were scanned and every key
               in column 7 ghosted onto them. The other scan path (CB55h)
               has LDM #FFh,$00. */
            { 0xcb40, { 0x80, 0x3c, 0xff, 0x02, 0x60 }, 5, 0x00 },        /* LDM #FFh,$00 */
            /* Commands 20h-3Fh (read KBC RAM; 20h = command byte at $40) map
               the index with "CMP #60h / BCS / ADC #60h"; the matching write
               path (60h-7Fh, D19Eh) has CMP #40h. With 60h the command byte
               read returned $A0, and Easy-Setup's read-modify-write of the
               command byte (set bit 5) cleared XLAT and the IRQ1 enable. */
            { 0xd180, { 0x60, 0xb0, 0x02, 0x69, 0x60 }, 5, 0x40 },        /* CMP #40h */
            { 0xd250, { 0x00, 0x29, 0x20, 0x0f, 0xc2 }, 5, 0xaf },       /* SEB 5,$29 (cf. DB67h) */
            /* keyboard command FDh (set 3, make-only keys): like FBh (D6CAh)
               and FCh (D6E5h) "LDM #lo,$60 / LDM #hi,$61 / LDY #cmd / BRA";
               as dumped "SEC / ASL A / RTS" fell out of the jump table */
            { 0xd700, { 0x38, 0x0a, 0x60, 0x3c, 0xd7, 0x61, 0xa0 }, 7, 0x3c }, /* LDM #0Ah,$60 */
            { 0xd770, { 0x00, 0x81, 0xce, 0xa0, 0xff }, 5, 0x20 },       /* JSR $CE81 */
            { 0xd840, { 0x00, 0xef, 0x60, 0x3c, 0xd6, 0x61 }, 6, 0x3c }, /* LDM #EFh,$60 */
            { 0xda00, { 0x00, 0x67, 0x01, 0x8b }, 4, 0xd7 },             /* BBC 6,$67,+1 */
            { 0xdac0, { 0x00, 0x42, 0xea, 0xea, 0x78 }, 5, 0x58 },       /* CLI before STP */
            { 0xdbd0, { 0x00, 0x62, 0xd0, 0xe9 }, 4, 0xc4 },             /* CPY $62 */
            /* suspend path (DBB1 commands 10h/0Ah/11h): "LDX #AAh / JSR $C3D8"
               as at DAA6h and DBE1h; as dumped it calls C3C0h, the middle of
               an instruction, and the KBC ran off into RAM after a resume */
            { 0xdb40, { 0xc0, 0xc3, 0x5f, 0x64 }, 4, 0xd8 },             /* JSR $C3D8 */
            /* wait loop after DBB1 command 12h (save state): "LDA $2F" reads
               no SFR, so a data byte on DBB1 was never taken and IBF stayed
               set (endless loop); the same loop at DAE2h/DB00h reads DBB1 */
            { 0xdc00, { 0x2f, 0x80, 0xf6, 0xa5, 0x2b, 0xc9, 0x13 }, 7, 0x2b }, /* LDA $2B */
            { 0xe050, { 0xb2, 0x0e, 0x20, 0xd8, 0xc3 }, 5, 0xb0 },       /* BCS +0Eh (DBB1 cmd 20h, queue empty) */
            { 0xe0c0, { 0x00, 0x44, 0xc3, 0xc9, 0x00 }, 5, 0x20 },       /* JSR $C344 */
            { 0xe110, { 0x00, 0x00, 0x19, 0x3c, 0xb1, 0x1a }, 6, 0x3c }, /* LDM #00h,$19 */
            { 0xe170, { 0x00, 0x08, 0x3c, 0x01, 0x61, 0x80 }, 6, 0x80 }, /* BRA +8 */
            { 0xe470, { 0x00, 0x60, 0x48, 0x8a, 0x48 }, 5, 0x68 },       /* PLA (strlen helper) */
            { 0xe500, { 0x00, 0xa5, 0x29, 0x29, 0x0f, 0x09, 0x40 }, 7, 0x29 }, /* STA $29 */
        };
        for (unsigned i = 0; i < sizeof(kbc_fix) / sizeof(kbc_fix[0]); i++) {
            if (!memcmp(&dev->kbc.mem[kbc_fix[i].addr], kbc_fix[i].ctx, kbc_fix[i].nctx)) {
                mcu_log("kbc.bin: %04Xh %02Xh -> %02Xh\n", kbc_fix[i].addr,
                        dev->kbc.mem[kbc_fix[i].addr], kbc_fix[i].fix);
                dev->kbc.mem[kbc_fix[i].addr] = kbc_fix[i].fix;
            }
        }
    }
    dev->pmcu.present = mcu_load(&dev->pmcu, "roms/machines/ibmpc110/power.bin");
    if (dev->pmcu.present) {
        /* power.BIN has the same kind of dump fault as kbc.bin, at addresses
           ending in 0h, but as wrong bits rather than 00h (see
           vm/MCU_NOTES.md). Found by tracing the code from the vectors, the
           command table DC89h and the power-state table CD47h. */
        static const struct {
            uint16_t addr;
            uint8_t  ctx[8];
            uint8_t  nctx, fix;
        } pmcu_fix[] = {
            /* "LDA $6E / BEQ C300 / DEC A / STA $6E / RTS"; C301h is a
               routine called from C4ECh, C667h, CC93h and CCE0h */
            { 0xc300, { 0x63, 0x20, 0x52, 0xd0 }, 4, 0x60 },             /* RTS */
            /* end of C301h (table lookup into $5B/$5C); C311h starts with PHP */
            { 0xc310, { 0x62, 0x08, 0x20, 0x52, 0xd0 }, 5, 0x60 },       /* RTS */
            /* "LDA $71 / STA $F7 / JSR C9ABh / BCS C9AAh" as at C98Eh, C99Fh */
            { 0xc980, { 0x87, 0xf7, 0x20, 0xab, 0xc9, 0xb0, 0x23 }, 7, 0x85 },
            /* MemoPad packet: the sender's count is $D8 (DC6Fh, K command) */
            { 0xdc00, { 0xd0, 0x3c, 0x00, 0xd9 }, 4, 0xd8 },                     /* LDM #03h,$D8 */
            /* "CMP #FFh / BEQ" must reach "LDA #00h / RTS" at E536h, not the
               table at E539h */
            { 0xe530, { 0x0d, 0xaa, 0xbd, 0x39, 0xe5 }, 5, 0x05 },
            /* end of the 16-bit decrement E61Dh ("PHA / LDA,Y / SEC / SBC #1
               / STA,Y / LDA 1,Y / SBC #0 / STA 1,Y / PLA / RTS"): E631h,
               E651h and E669h are 32/24/16-bit adds, each ending in RTS.
               As dumped (ADC ($18,X)) the decrement ran on into the 32-bit
               add and put the A/D sample back on the sample counter ($5D,
               $5F: D6BCh, D6D3h), so the current sampling never ended, the
               main loop never found the A/D idle (C1A3h) to reload the
               watchdog $E9 (C184h), and the PMCU reset itself about every
               40 s, never getting to the battery capacity. */
            { 0xe630, { 0x61, 0x18, 0x79, 0x00, 0x00 }, 5, 0x60 },       /* RTS */
            /* state 1/3 entry E877h is state 0 entry E843h less two lines:
               "CLB 7,$D3" ($DF is the UART transmit counter) */
            { 0xe880, { 0xdf, 0xdf, 0x80, 0xff, 0x80 }, 5, 0xd3 },
            /* end of the L-command pattern output E200h ("CLB 6,$BF / RTS");
               E231h is its FFh-terminated table "00 01 03 02 00 02 00 FF"
               (read by LDA $E231,X at E208h). As dumped (TST $00 / ORA
               ($03,X) / JSR ($00)) the routine jumped through P0/P0D, so an
               "L" command crashed the PMCU (found 2026-12-06). */
            { 0xe230, { 0x64, 0x00, 0x01, 0x03, 0x02, 0x00, 0x02, 0x00 }, 8, 0x60 }, /* RTS */
        };
        for (unsigned i = 0; i < sizeof(pmcu_fix) / sizeof(pmcu_fix[0]); i++) {
            if (!memcmp(&dev->pmcu.mem[pmcu_fix[i].addr], pmcu_fix[i].ctx, pmcu_fix[i].nctx)) {
                mcu_log("power.bin: %04Xh %02Xh -> %02Xh\n", pmcu_fix[i].addr,
                        dev->pmcu.mem[pmcu_fix[i].addr], pmcu_fix[i].fix);
                dev->pmcu.mem[pmcu_fix[i].addr] = pmcu_fix[i].fix;
            }
        }
    }
    pc110_mcu_reset_dev(dev);
    if (pc110_pmcu_kept && dev->pmcu.present && !pc110_stby_dead) {
        pc110_mcu_t m = *pc110_pmcu_kept;

        m.dev      = dev;
        m.peer     = &dev->kbc;
        m.cpu.priv = &dev->pmcu;
        dev->pmcu  = m;
        mcu_log("power MCU kept over the power-off (pc=%04X)\n", dev->pmcu.cpu.pc);
    } else
        mcu_reset(&dev->pmcu);

    io_sethandler(0x0060, 0x0001, pc110_kbc_host_read, NULL, NULL, pc110_kbc_host_write, NULL, NULL, dev);
    io_sethandler(0x0064, 0x0001, pc110_kbc_host_read, NULL, NULL, pc110_kbc_host_write, NULL, NULL, dev);
    io_sethandler(0x15e8, 0x0001, pc110_kbc_host_read, NULL, NULL, pc110_kbc_host_write, NULL, NULL, dev);
    io_sethandler(0x15ec, 0x0001, pc110_kbc_host_read, NULL, NULL, pc110_kbc_host_write, NULL, NULL, dev);

    keyboard_set_input_handler(pc110_kbd_input, dev);

    /* The internal pointing device takes the host mouse when the machine's
       mouse is set to "Internal" (two buttons). */
    if (mouse_type == MOUSE_TYPE_INTERNAL) {
        mouse_reset(); /* starts the poll timer before mouse_priv is set */
        mouse_set_buttons(2);
        mouse_set_poll(pd_poll, dev);
    }

    timer_add(&dev->timer, pc110_mcu_tick, dev, 0);
    timer_on_auto(&dev->timer, SLICE_US);

    dev->bz_src   = sound_source_add_stream(I_MUSIC, pc110_buzzer_get_buffer, dev);
    dev->bz_clock = sound_source_get_pos_ptr(dev->bz_src);

    return dev;
}

/* ---- the KBC's buzzer --------------------------------------------------------
   KB_SPKR_PUSH = KBC pin 58, P61/CNTR0 (schematic sheet 22). The firmware
   sets P61 to output and Timer X to pulse output mode at reset (table
   E566h: P6 = 02h, P6D = 02h, TM (23h) = 0Dh: pulse output, CNTR0 starts
   low, count stopped; prescaler X = 04h). Its sound player (Timer 1
   interrupt C0DBh, about every 4.2 ms) writes the note to Timer X (25h)
   and clears TM bit 3 to sound it, sets bit 3 to stop. In pulse output
   mode CNTR0 inverts at every Timer X underflow (M38813 datasheet,
   "Timer X"), so the tone is f(XIN)/16 / (prescaler X + 1) / (Timer X +
   1) / 2: the volume keys' beep (sequence C1A9h, 3Dh for 119 ticks) is
   403 Hz for 0.5 s. On the board KB_SPKR_PUSH joins the PC speaker (SPKR)
   and the PC card's speaker at Q6's base (10k each, ORed); Q6 drives the
   mixer through C25 (AC coupled) and the volume pot. Here: a square wave
   of the PC speaker's size (0/1400h), through the same volume. A stopped
   timer leaves the pin still: nothing passes C25. */
/* The tone CNTR0 gives with the KBC's registers as they are, 0 = still */
static double
pc110_buzzer_hz(const pc110_mcu_t *m)
{
    const uint8_t tm = m->mem[0x23];

    if (!m->present || ((tm & 0x0b) != 0x01) || !(m->mem[0x0d] & 0x02))
        return 0.0;
    return 4000000.0 / 16.0 / (m->mem[0x24] + 1) / (m->mem[0x25] + 1) / 2.0;
}

/* Render the wave up to now (the MCUs run in SLICE_US slices, so "now" is
   good to 100 us), as the PC speaker does (snd_speaker.c): called before
   the KBC writes a register the tone depends on, and at each block. A
   click (one 4.2 ms tick of the player) then sounds whole, and at once. */
static void
pc110_buzzer_update(pc110_kbc_t *dev)
{
    const int clk = SOUND_CLOCK(dev->bz_clock, music_pos_global);
    const double hz = pc110_buzzer_hz(&dev->kbc);

    if (hz != dev->bz_hz) {
        if (dev->bz_hz != 0.0)
            mcu_log("KBC buzzer: %.0f Hz for %d samples\n", dev->bz_hz, dev->bz_count);
        mcu_log("KBC buzzer: %.0f Hz\n", hz);
        dev->bz_count = 0;
        if (dev->bz_hz == 0.0)
            dev->bz_phase = 0.0; /* CNTR0 starts low (TM bit 2 = 1) */
        dev->bz_hz = hz;
    }
    for (; (dev->bz_pos < clk) && (dev->bz_pos < MUSICBUFLEN); dev->bz_pos++) {
        int32_t val = 0;

        if (hz != 0.0) {
            dev->bz_count++;
            val = (((long) dev->bz_phase) & 1) ? 0x1400 : 0;
            dev->bz_phase += 2.0 * hz / (double) MUSIC_FREQ; /* half periods */
            if (dev->bz_phase >= 65536.0)
                dev->bz_phase -= 65536.0;
        }
        dev->bz_buf[dev->bz_pos] = val;
    }
}

static void
pc110_buzzer_get_buffer(int32_t *buffer, uint16_t len, void *priv)
{
    pc110_kbc_t *dev  = (pc110_kbc_t *) priv;
    const double gain = pc110_audio_gain();

    pc110_buzzer_update(dev);
    for (uint16_t c = 0; c < len; c++) {
        const int32_t val = (int32_t) (((c < dev->bz_pos) ? dev->bz_buf[c] : 0) * gain);

        buffer[c * 2] += val;
        buffer[c * 2 + 1] += val;
    }
    dev->bz_pos = 0;
}

static void
pc110_mcu_close(void *priv)
{
    pc110_kbc_t *dev = (pc110_kbc_t *) priv;

    if (dev->bz_src)
        sound_source_remove(dev->bz_src);
    if (dev->pmcu.present && !pc110_stby_dead) {
        if (!pc110_pmcu_kept)
            pc110_pmcu_kept = (pc110_mcu_t *) malloc(sizeof(pc110_mcu_t));
        if (pc110_pmcu_kept)
            *pc110_pmcu_kept = dev->pmcu;
    }
    if (pc110_mcu_cur == priv)
        pc110_mcu_cur = NULL;
    for (int i = 0; i < pmcu_trace_n; i++)
        mcu_log("PMCU trace %04X: %u\n", pmcu_trace_pc[i], pmcu_trace_cnt[i]);
    keyboard_set_input_handler(NULL, NULL);
    if (mcu_logf)
        fflush(mcu_logf);
    free(priv);
}

static int
pc110_mcu_available(void)
{
    return rom_present("roms/machines/ibmpc110/kbc.bin") && rom_present("roms/machines/ibmpc110/power.bin");
}

const device_t pc110_mcu_device = {
    .name          = "IBM PC110 KBC (M38813) + power MCU (M38223)",
    .internal_name = "pc110_mcu",
    .flags         = 0,
    .local         = 0,
    .init          = pc110_mcu_init,
    .close         = pc110_mcu_close,
    .reset         = pc110_mcu_reset_dev,
    .available     = pc110_mcu_available,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};
