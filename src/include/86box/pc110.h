/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          IBM PC110: the interface between the machine and its panel
 *          window (qt/qt_pc110panel.cpp).
 */
#ifndef EMU_PC110_H
#define EMU_PC110_H

#ifdef __cplusplus
extern "C" {
#endif

/* 1 while the machine is the PC110 */
extern int  pc110_ui_present(void);
/* Queue a "machine <name> [value]" control (power, lid, dock, fdd, ac,
   crt); made on the CPU thread. Safe from the UI thread. */
extern void pc110_ui_request(const char *name, const char *value);
/* The last known value of a control, as "machine <name>" returns it
   (power: 0 running, 1 suspended, 2 off), or -1. */
extern int  pc110_ui_get(const char *name);

/* The TrackPoint stick: force -1000..1000, x to the right, y down; 0, 0 =
   let go. The click buttons: bit 0 = left line, bit 1 = right line (each
   line has two buttons on the machine). Plain stores, safe from the UI
   thread; the pointing head model (m_at_pc110_mcu.c) reads them. */
/* The status LCD: the PMCU's display RAM 0040h-0044h (one byte per two
   segment pins, bits 3-0 = SEG(2n) COM0-3, bits 7-4 = SEG(2n+1) COM0-3).
   pc110_ui_lcd() copies the last snapshot (UI thread) and returns 1 while
   the LCD is on (LM bit 3). pc110_pmcu_lcd() reads the PMCU (CPU thread). */
#define PC110_LCD_BYTES 5
extern int  pc110_ui_lcd(uint8_t *ram);
extern int  pc110_pmcu_lcd(uint8_t *ram, int n, uint8_t *lm);

extern int  pc110_mcu_peek(int pmcu, int a);

/* The audio volume after the mixer (DS1669, 0.0-1.0), for sources the
   machine mixes itself (the KBC buzzer). */
extern double pc110_audio_gain(void);

/* The battery pack (m_at_pc110_mcu.c): present (-1 = leave), charge level
   in % (-1 = leave). Kept over power cycles. */
extern void pc110_ui_battery(int present, int level);
extern int  pc110_ui_get_battery(int *level);

extern void pc110_ui_trackpoint(int fx, int fy);
/* The MemoPad: pen down (0/1) and its place, 0-1000 from the left / top.
   Plain stores, safe from the UI thread. */
extern void pc110_ui_memopad(int down, int x, int y);
extern void pc110_ui_buttons(int mask);
extern int  pc110_ui_get_buttons(void);

#ifdef __cplusplus
}
#endif

#endif /*EMU_PC110_H*/
