/*
 * Mitsubishi MELPS 740 CPU core (see m740_core.h).
 *
 * Instruction set and semantics follow MAME's m740 core (BSD-3-Clause,
 * Olivier Galibert); the opcode map in m740_tab.inc is generated from MAME's
 * dm740.lst. Cycle counts are approximate (6502-like).
 */
#include <stdint.h>
#include "m740_core.h"
#include "m740_tab.inc"

#define RD(a)    cpu->read(cpu->priv, (uint16_t) (a))
#define WR(a, v) cpu->write(cpu->priv, (uint16_t) (a), (uint8_t) (v))
#define FETCH()  RD(cpu->pc++)

static inline void
set_nz(m740_t *cpu, uint8_t v)
{
    cpu->p &= ~(M740_F_N | M740_F_Z);
    if (!v)
        cpu->p |= M740_F_Z;
    else if (v & 0x80)
        cpu->p |= M740_F_N;
}

static inline void
push(m740_t *cpu, uint8_t v)
{
    WR(0x0100 | cpu->s, v);
    cpu->s--;
}

static inline uint8_t
pull(m740_t *cpu)
{
    cpu->s++;
    return RD(0x0100 | cpu->s);
}

static uint8_t
do_adc(m740_t *cpu, uint8_t a, uint8_t val)
{
    uint8_t c = (cpu->p & M740_F_C) ? 1 : 0;

    cpu->p &= ~(M740_F_N | M740_F_V | M740_F_Z | M740_F_C);
    if (cpu->p & M740_F_D) {
        uint8_t al = (a & 15) + (val & 15) + c;
        uint8_t ah;
        if (al > 9)
            al += 6;
        ah = (a >> 4) + (val >> 4) + (al > 15);
        if (!(uint8_t) (a + val + c))
            cpu->p |= M740_F_Z;
        else if (ah & 8)
            cpu->p |= M740_F_N;
        if (~(a ^ val) & (a ^ (ah << 4)) & 0x80)
            cpu->p |= M740_F_V;
        if (ah > 9)
            ah += 6;
        if (ah > 15)
            cpu->p |= M740_F_C;
        return (uint8_t) ((ah << 4) | (al & 15));
    } else {
        uint16_t sum = a + val + c;
        if (!(uint8_t) sum)
            cpu->p |= M740_F_Z;
        else if (sum & 0x80)
            cpu->p |= M740_F_N;
        if (~(a ^ val) & (a ^ sum) & 0x80)
            cpu->p |= M740_F_V;
        if (sum & 0xff00)
            cpu->p |= M740_F_C;
        return (uint8_t) sum;
    }
}

static uint8_t
do_sbc(m740_t *cpu, uint8_t a, uint8_t val)
{
    uint8_t  c    = (cpu->p & M740_F_C) ? 0 : 1;
    uint16_t diff = a - val - c;

    cpu->p &= ~(M740_F_N | M740_F_V | M740_F_Z | M740_F_C);
    if (!(uint8_t) diff)
        cpu->p |= M740_F_Z;
    else if (diff & 0x80)
        cpu->p |= M740_F_N;
    if ((a ^ val) & (a ^ diff) & 0x80)
        cpu->p |= M740_F_V;
    if (!(diff & 0xff00))
        cpu->p |= M740_F_C;
    if (cpu->p & M740_F_D) {
        uint8_t al = (a & 15) - (val & 15) - c;
        uint8_t ah;
        if ((int8_t) al < 0)
            al -= 6;
        ah = (a >> 4) - (val >> 4) - ((int8_t) al < 0);
        if ((int8_t) ah < 0)
            ah -= 6;
        return (uint8_t) ((ah << 4) | (al & 15));
    }
    return (uint8_t) diff;
}

static void
do_cmp(m740_t *cpu, uint8_t r, uint8_t val)
{
    uint16_t d = r - val;

    cpu->p &= ~(M740_F_N | M740_F_Z | M740_F_C);
    if (!(uint8_t) d)
        cpu->p |= M740_F_Z;
    else if (d & 0x80)
        cpu->p |= M740_F_N;
    if (r >= val)
        cpu->p |= M740_F_C;
}

void
m740_reset(m740_t *cpu)
{
    cpu->a = cpu->x = cpu->y = 0;
    cpu->s       = 0xff;
    cpu->p       = M740_F_I;
    cpu->waiting = 0;
    cpu->pc      = RD(0xfffc) | (RD(0xfffd) << 8);
}

static void
take_irq(m740_t *cpu, uint16_t vec)
{
    push(cpu, cpu->pc >> 8);
    push(cpu, cpu->pc & 0xff);
    push(cpu, cpu->p & ~M740_F_B);
    cpu->p |= M740_F_I;
    cpu->pc = RD(vec) | (RD(vec + 1) << 8);
}

int
m740_step(m740_t *cpu)
{
    uint8_t  op, mode, o, v, bit;
    uint16_t ea = 0, t;
    int      cyc = 2;

    if (cpu->waiting) {
        if (!cpu->irq_pending(cpu->priv)) {
            cpu->clk += 4;
            return 4;
        }
        cpu->waiting = 0;
    }
    if (!(cpu->p & M740_F_I)) {
        uint16_t vec = cpu->irq_ack(cpu->priv);
        if (vec) {
            take_irq(cpu, vec);
            cpu->clk += 7;
            return 7;
        }
    }

    op   = FETCH();

    /* 38000-series additions (not in the base 740 map):
       MUL zz,X (62h): A * M(zz+X) -> low byte in A, high byte to M(S), S-1
       DIV zz,X (E2h): (M(zz+X+1):M(zz+X)) / A -> quotient in A,
                       remainder to M(S), S-1 */
    if ((op == 0x62) || (op == 0xe2)) {
        uint8_t zz = (uint8_t) (FETCH() + cpu->x);
        if (op == 0x62) {
            uint16_t r = (uint16_t) cpu->a * RD(zz);
            push(cpu, r >> 8);
            cpu->a = r & 0xff;
            cyc    = 15;
        } else {
            uint16_t dividend = RD(zz) | (RD((uint8_t) (zz + 1)) << 8);
            if (cpu->a) {
                push(cpu, dividend % cpu->a);
                cpu->a = (uint8_t) (dividend / cpu->a);
            } else
                push(cpu, 0);
            cyc = 16;
        }
        cpu->clk += cyc;
        return cyc;
    }

    o    = op_tab[op];
    mode = mode_tab[op];
    bit  = (op >> 5) & 7;

    /* Effective address. */
    switch (mode) {
        case M_ZPG:
            ea  = FETCH();
            cyc = 3;
            break;
        case M_ZPX:
            ea  = (uint8_t) (FETCH() + cpu->x);
            cyc = 4;
            break;
        case M_ZPY:
            ea  = (uint8_t) (FETCH() + cpu->y);
            cyc = 4;
            break;
        case M_ABA:
        case M_ADR:
            ea = FETCH();
            ea |= FETCH() << 8;
            cyc = 4;
            break;
        case M_ABX:
            ea = FETCH();
            ea |= FETCH() << 8;
            ea += cpu->x;
            cyc = 5;
            break;
        case M_ABY:
            ea = FETCH();
            ea |= FETCH() << 8;
            ea += cpu->y;
            cyc = 5;
            break;
        case M_IND:
            ea = FETCH();
            ea |= FETCH() << 8;
            break;
        case M_IDX:
            t   = (uint8_t) (FETCH() + cpu->x);
            ea  = RD(t) | (RD((uint8_t) (t + 1)) << 8);
            cyc = 6;
            break;
        case M_IDY:
            t   = FETCH();
            ea  = (RD(t) | (RD((uint8_t) (t + 1)) << 8)) + cpu->y;
            cyc = 6;
            break;
        case M_IMM:
            ea = cpu->pc++;
            break;
        default:
            break;
    }

    /* T flag: ORA/AND/EOR/ADC/LDA/CMP/SBC use the zero-page byte at (X)
       as the accumulator. */
    if ((cpu->p & M740_F_T) && (mode != M_BAC) && (mode != M_ACC) &&
        ((o == O_ORA) || (o == O_AND) || (o == O_EOR) || (o == O_ADC) ||
         (o == O_LDA) || (o == O_CMP) || (o == O_SBC))) {
        uint8_t m   = RD(ea);
        uint8_t acc = RD(cpu->x);
        cyc += 2;
        switch (o) {
            case O_ORA:
                acc |= m;
                set_nz(cpu, acc);
                WR(cpu->x, acc);
                break;
            case O_AND:
                acc &= m;
                set_nz(cpu, acc);
                WR(cpu->x, acc);
                break;
            case O_EOR:
                acc ^= m;
                set_nz(cpu, acc);
                WR(cpu->x, acc);
                break;
            case O_ADC:
                WR(cpu->x, do_adc(cpu, acc, m));
                break;
            case O_SBC:
                WR(cpu->x, do_sbc(cpu, acc, m));
                break;
            case O_LDA:
                set_nz(cpu, m);
                WR(cpu->x, m);
                break;
            case O_CMP:
                do_cmp(cpu, acc, m);
                break;
            default:
                break;
        }
        cpu->clk += cyc;
        return cyc;
    }

    switch (o) {
        case O_ORA:
            cpu->a |= RD(ea);
            set_nz(cpu, cpu->a);
            break;
        case O_AND:
            cpu->a &= RD(ea);
            set_nz(cpu, cpu->a);
            break;
        case O_EOR:
            cpu->a ^= RD(ea);
            set_nz(cpu, cpu->a);
            break;
        case O_ADC:
            cpu->a = do_adc(cpu, cpu->a, RD(ea));
            break;
        case O_SBC:
            cpu->a = do_sbc(cpu, cpu->a, RD(ea));
            break;
        case O_CMP:
            do_cmp(cpu, cpu->a, RD(ea));
            break;
        case O_CPX:
            do_cmp(cpu, cpu->x, RD(ea));
            break;
        case O_CPY:
            do_cmp(cpu, cpu->y, RD(ea));
            break;
        case O_LDA:
            cpu->a = RD(ea);
            set_nz(cpu, cpu->a);
            break;
        case O_LDX:
            cpu->x = RD(ea);
            set_nz(cpu, cpu->x);
            break;
        case O_LDY:
            cpu->y = RD(ea);
            set_nz(cpu, cpu->y);
            break;
        case O_STA:
            WR(ea, cpu->a);
            break;
        case O_STX:
        case O_SHX:
            WR(ea, cpu->x);
            break;
        case O_STY:
        case O_SHY:
            WR(ea, cpu->y);
            break;
        case O_BIT:
            v = RD(ea);
            cpu->p &= ~(M740_F_N | M740_F_V | M740_F_Z);
            cpu->p |= v & (M740_F_N | M740_F_V);
            if (!(cpu->a & v))
                cpu->p |= M740_F_Z;
            break;
        case O_TST:
            set_nz(cpu, RD(ea));
            break;

        case O_ASL:
        case O_ROL:
        case O_LSR:
        case O_ROR:
        case O_INC:
        case O_DEC:
        case O_COM:
        case O_RRF:
            v = (mode == M_ACC) ? cpu->a : RD(ea);
            switch (o) {
                case O_ASL:
                    cpu->p = (cpu->p & ~M740_F_C) | (v >> 7);
                    v <<= 1;
                    break;
                case O_ROL:
                    t      = (cpu->p & M740_F_C) ? 1 : 0;
                    cpu->p = (cpu->p & ~M740_F_C) | (v >> 7);
                    v      = (uint8_t) ((v << 1) | t);
                    break;
                case O_LSR:
                    cpu->p = (cpu->p & ~M740_F_C) | (v & 1);
                    v >>= 1;
                    break;
                case O_ROR:
                    t      = (cpu->p & M740_F_C) ? 0x80 : 0;
                    cpu->p = (cpu->p & ~M740_F_C) | (v & 1);
                    v      = (uint8_t) ((v >> 1) | t);
                    break;
                case O_INC:
                    v++;
                    break;
                case O_DEC:
                    v--;
                    break;
                case O_COM:
                    v ^= 0xff;
                    break;
                case O_RRF:
                    v = (uint8_t) ((v << 4) | (v >> 4));
                    break;
                default:
                    break;
            }
            if (o != O_RRF)
                set_nz(cpu, v);
            if (mode == M_ACC)
                cpu->a = v;
            else {
                WR(ea, v);
                cyc += 2;
            }
            break;

        case O_LDM:
            v  = FETCH();
            ea = FETCH();
            WR(ea, v);
            cyc = 4;
            break;

        case O_SEB:
        case O_CLB:
            if (mode == M_BAC) {
                if (o == O_SEB)
                    cpu->a |= 1 << bit;
                else
                    cpu->a &= ~(1 << bit);
            } else {
                ea = FETCH();
                v  = RD(ea);
                if (o == O_SEB)
                    v |= 1 << bit;
                else
                    v &= ~(1 << bit);
                WR(ea, v);
                cyc = 5;
            }
            break;

        case O_BBS:
        case O_BBC:
            if (mode == M_BAR)
                v = cpu->a;
            else {
                ea  = FETCH();
                v   = RD(ea);
                cyc = 5;
            }
            t = FETCH();
            if (!!(v & (1 << bit)) == (o == O_BBS)) {
                cpu->pc += (int8_t) t;
                cyc += 2;
            }
            break;

        case O_BPL:
        case O_BMI:
        case O_BVC:
        case O_BVS:
        case O_BCC:
        case O_BCS:
        case O_BNE:
        case O_BEQ:
        case O_BRA:
            {
                int take;
                t = FETCH();
                switch (o) {
                    case O_BPL:
                        take = !(cpu->p & M740_F_N);
                        break;
                    case O_BMI:
                        take = !!(cpu->p & M740_F_N);
                        break;
                    case O_BVC:
                        take = !(cpu->p & M740_F_V);
                        break;
                    case O_BVS:
                        take = !!(cpu->p & M740_F_V);
                        break;
                    case O_BCC:
                        take = !(cpu->p & M740_F_C);
                        break;
                    case O_BCS:
                        take = !!(cpu->p & M740_F_C);
                        break;
                    case O_BNE:
                        take = !(cpu->p & M740_F_Z);
                        break;
                    case O_BEQ:
                        take = !!(cpu->p & M740_F_Z);
                        break;
                    default:
                        take = 1;
                        break;
                }
                if (take) {
                    cpu->pc += (int8_t) t;
                    cyc = 3;
                }
            }
            break;

        case O_JMP:
            if (mode == M_ADR)
                cpu->pc = ea;
            else if (mode == M_IND)
                cpu->pc = RD(ea) | (RD((ea & 0xff00) | ((ea + 1) & 0xff)) << 8);
            else { /* JMP (zp) */
                t       = FETCH();
                cpu->pc = RD(t) | (RD((uint8_t) (t + 1)) << 8);
            }
            cyc = 3;
            break;
        case O_JSR:
            if (mode == M_ADR) {
                cpu->pc--;
                push(cpu, cpu->pc >> 8);
                push(cpu, cpu->pc & 0xff);
                cpu->pc = ea;
            } else {
                /* JSR (zp) / JSR \$FFnn: push the address of the last byte. */
                t = FETCH();
                cpu->pc--;
                push(cpu, cpu->pc >> 8);
                push(cpu, cpu->pc & 0xff);
                if (mode == M_SPG)
                    cpu->pc = 0xff00 | t;
                else
                    cpu->pc = RD(t) | (RD((uint8_t) (t + 1)) << 8);
            }
            cyc = 6;
            break;
        case O_RTS:
            cpu->pc = pull(cpu);
            cpu->pc |= pull(cpu) << 8;
            cpu->pc++;
            cyc = 6;
            break;
        case O_RTI:
            cpu->p  = pull(cpu) | M740_F_B;
            cpu->pc = pull(cpu);
            cpu->pc |= pull(cpu) << 8;
            cyc = 6;
            break;
        case O_BRK:
            cpu->pc++;
            push(cpu, cpu->pc >> 8);
            push(cpu, cpu->pc & 0xff);
            push(cpu, cpu->p | M740_F_B);
            cpu->p |= M740_F_I;
            cpu->pc = RD(0xffdc) | (RD(0xffdd) << 8);
            cyc     = 7;
            break;

        case O_PHA:
            push(cpu, cpu->a);
            cyc = 3;
            break;
        case O_PHP:
            push(cpu, cpu->p | M740_F_B);
            cyc = 3;
            break;
        case O_PLA:
            cpu->a = pull(cpu);
            set_nz(cpu, cpu->a);
            cyc = 4;
            break;
        case O_PLP:
            cpu->p = pull(cpu) | M740_F_B;
            cyc    = 4;
            break;

        case O_TAX:
            cpu->x = cpu->a;
            set_nz(cpu, cpu->x);
            break;
        case O_TAY:
            cpu->y = cpu->a;
            set_nz(cpu, cpu->y);
            break;
        case O_TXA:
            cpu->a = cpu->x;
            set_nz(cpu, cpu->a);
            break;
        case O_TYA:
            cpu->a = cpu->y;
            set_nz(cpu, cpu->a);
            break;
        case O_TSX:
            cpu->x = cpu->s;
            set_nz(cpu, cpu->x);
            break;
        case O_TXS:
            cpu->s = cpu->x;
            break;
        case O_INX:
            cpu->x++;
            set_nz(cpu, cpu->x);
            break;
        case O_INY:
            cpu->y++;
            set_nz(cpu, cpu->y);
            break;
        case O_DEX:
            cpu->x--;
            set_nz(cpu, cpu->x);
            break;
        case O_DEY:
            cpu->y--;
            set_nz(cpu, cpu->y);
            break;

        case O_CLC:
            cpu->p &= ~M740_F_C;
            break;
        case O_SEC:
            cpu->p |= M740_F_C;
            break;
        case O_CLI:
            cpu->p &= ~M740_F_I;
            break;
        case O_SEI:
            cpu->p |= M740_F_I;
            break;
        case O_CLV:
            cpu->p &= ~M740_F_V;
            break;
        case O_CLD:
            cpu->p &= ~M740_F_D;
            break;
        case O_SED:
            cpu->p |= M740_F_D;
            break;
        case O_CLT:
            cpu->p &= ~M740_F_T;
            break;
        case O_SET:
            cpu->p |= M740_F_T;
            break;

        case O_WIT:
        case O_STP:
            cpu->waiting = 1;
            break;

        case O_NOP:
            if ((mode == M_ZPG) || (mode == M_ZPX) || (mode == M_ABA) || (mode == M_ABX) || (mode == M_IMM))
                (void) RD(ea);
            break;
        case O_KIL:
        default:
            break;
    }

    cpu->clk += cyc;
    return cyc;
}
