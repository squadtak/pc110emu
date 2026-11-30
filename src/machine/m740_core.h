/*
 * Mitsubishi MELPS 740 (M3822x / M3881x ...) CPU core, used for the IBM PC110
 * keyboard controller (M38813) and power-management MCU (M38223).
 *
 * Instruction set and semantics follow MAME's m740 core (BSD-3-Clause,
 * Olivier Galibert); this is an independent C implementation.
 */
#ifndef M740_CORE_H
#define M740_CORE_H

#include <stdint.h>

#define M740_F_C 0x01
#define M740_F_Z 0x02
#define M740_F_I 0x04
#define M740_F_D 0x08
#define M740_F_B 0x10
#define M740_F_T 0x20
#define M740_F_V 0x40
#define M740_F_N 0x80

typedef struct m740_t {
    uint8_t  a, x, y, s, p;
    uint16_t pc;
    int      waiting; /* WIT/STP: halted until an interrupt request */

    /* Bus. */
    uint8_t (*read)(void *priv, uint16_t addr);
    void    (*write)(void *priv, uint16_t addr, uint8_t val);
    /* Returns the vector address of the highest-priority pending and enabled
       interrupt, and acknowledges it (clears its request bit) - or 0. Only
       called when the I flag is clear. */
    uint16_t (*irq_ack)(void *priv);
    /* Returns non-zero when any interrupt request is pending (wakes WIT/STP). */
    int (*irq_pending)(void *priv);
    void *priv;

    uint64_t clk; /* total CPU cycles executed */
} m740_t;

extern void m740_reset(m740_t *cpu);
/* Execute one instruction (or take one interrupt). Returns CPU cycles used. */
extern int m740_step(m740_t *cpu);

#endif
