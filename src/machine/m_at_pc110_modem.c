/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          IBM Palm Top PC110 internal modem.
 *
 *          The modem module (connector J8) is wired to UART 1 of the
 *          FDC37C665 Super I/O (TXD1/RXD1/RTS1/CTS1/DTR1/DSR1/DCD1/RI1) and
 *          powered by PLUTO's MODEM_ENABLE. The BIOS switches it on and off
 *          together with UART 1 (SMI 8301h, virtual register 92h bit 7).
 *
 *          Power (schematic sheet 28): MODEM_ENABLE high turns on
 *          +5V_MODEM (Q18, Q16) and the TXD/RTS/DTR buffers (U64). It is
 *          PLUTO 02h bit 0, 0 = on: the SMM (3800:4939) clears it when it
 *          powers UART 1 (CR2 bit 3) and sets it when it powers UART 1
 *          down. Unpowered, the modem hears nothing and forgets its
 *          settings.
 *
 *          This is a minimal Hayes AT command responder, enough for the
 *          Easy-Setup "Internal Modem" test: command echo, ATI (a line
 *          starting with "Ver."), ATI2 (ROM test, "OK"), and the usual
 *          E/V/Q/Z/&F/H commands. It has no line: ATD and ATA answer
 *          NO CARRIER.
 */
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <86box/86box.h>
#include <86box/timer.h>
#include <86box/device.h>
#include <86box/serial.h>
#include <86box/plat_unused.h>
#include <86box/machine.h>

#define PM_OUT_SIZE 256
#define PM_CMD_SIZE 64
#define PM_BYTE_US  600.0 /* a little over one byte time at 19200 baud */

typedef struct pc110_modem_t {
    ser_port_t *port;
    pc_timer_t  timer;

    uint8_t out[PM_OUT_SIZE];
    int     out_head, out_tail;

    char cmd[PM_CMD_SIZE];
    int  cmd_len;
    char last_cmd[PM_CMD_SIZE];
    char prev; /* previous character, to find "AT" / "A/" */
    int  in_cmd;

    int echo, verbose, quiet;
    int power; /* MODEM_ENABLE */
} pc110_modem_t;

static pc110_modem_t *pm_cur;

enum {
    RES_OK         = 0,
    RES_NO_CARRIER = 3,
    RES_ERROR      = 4
};

static void
pm_put(pc110_modem_t *dev, uint8_t c)
{
    int next = (dev->out_tail + 1) % PM_OUT_SIZE;

    if (next == dev->out_head)
        return; /* full: drop */
    dev->out[dev->out_tail] = c;
    dev->out_tail           = next;
    if (!timer_is_on(&dev->timer))
        timer_on_auto(&dev->timer, PM_BYTE_US);
}

static void
pm_puts(pc110_modem_t *dev, const char *s)
{
    while (*s)
        pm_put(dev, (uint8_t) *s++);
}

static void
pm_line(pc110_modem_t *dev, const char *s)
{
    pm_puts(dev, "\r\n");
    pm_puts(dev, s);
    pm_puts(dev, "\r\n");
}

static void
pm_result(pc110_modem_t *dev, int res)
{
    static const char *text[] = { "OK", "CONNECT", "RING", "NO CARRIER", "ERROR" };
    char               num[8];

    if (dev->quiet)
        return;
    if (dev->verbose)
        pm_line(dev, text[res]);
    else {
        snprintf(num, sizeof(num), "%d\r", res);
        pm_puts(dev, num);
    }
}

static void
pm_defaults(pc110_modem_t *dev)
{
    dev->echo    = 1;
    dev->verbose = 1;
    dev->quiet   = 0;
}

static int
pm_number(const char **p)
{
    int n = 0;

    while ((**p >= '0') && (**p <= '9'))
        n = n * 10 + (*(*p)++ - '0');
    return n;
}

/* cmd holds what followed "AT", upper-cased, without spaces */
static void
pm_execute(pc110_modem_t *dev, const char *cmd)
{
    const char *p = cmd;
    int         n;

    while (*p) {
        char c = *p++;

        switch (c) {
            case 'E':
                dev->echo = !!pm_number(&p);
                break;
            case 'V':
                dev->verbose = !!pm_number(&p);
                break;
            case 'Q':
                dev->quiet = !!pm_number(&p);
                break;
            case 'Z':
                pm_number(&p);
                pm_defaults(dev);
                break;
            case 'I':
                n = pm_number(&p);
                if (n == 0)
                    pm_line(dev, "Ver.1.00");
                else if (n == 1)
                    pm_line(dev, "000");
                /* I2 (ROM test) only answers OK */
                break;
            case 'D':
            case 'A':
                /* no telephone line */
                pm_result(dev, RES_NO_CARRIER);
                return;
            case '&':
                {
                    char f = *p;

                    if (f)
                        p++;
                    pm_number(&p);
                    if (f == 'F')
                        pm_defaults(dev);
                }
                break;
            case 'S':
                pm_number(&p);
                if ((*p == '=') || (*p == '?')) {
                    p++;
                    pm_number(&p);
                }
                break;
            case 'H':
            case 'L':
            case 'M':
            case 'X':
            case 'B':
            case 'W':
            case 'O':
            case 'P':
            case 'T':
                pm_number(&p);
                break;
            default:
                pm_result(dev, RES_ERROR);
                return;
        }
    }
    pm_result(dev, RES_OK);
}

static void
pm_rx(UNUSED(struct serial_s *serial), void *priv, uint8_t data)
{
    pc110_modem_t *dev = (pc110_modem_t *) priv;
    char           c   = (char) (data & 0x7f);
    char           u   = ((c >= 'a') && (c <= 'z')) ? (char) (c - 0x20) : c;

    if (!dev->power)
        return;
    if (dev->echo)
        pm_put(dev, data);

    if (!dev->in_cmd) {
        if ((dev->prev == 'A') && (u == 'T')) {
            dev->in_cmd  = 1;
            dev->cmd_len = 0;
        } else if ((dev->prev == 'A') && (u == '/')) {
            /* repeat the last command */
            pm_execute(dev, dev->last_cmd);
            u = 0;
        }
        dev->prev = u;
        return;
    }

    if (c == '\r') {
        dev->cmd[dev->cmd_len] = 0;
        strcpy(dev->last_cmd, dev->cmd);
        dev->in_cmd = 0;
        dev->prev   = 0;
        pm_execute(dev, dev->cmd);
    } else if ((c == 8) || (c == 127)) {
        if (dev->cmd_len)
            dev->cmd_len--;
    } else if ((c != ' ') && (dev->cmd_len < (PM_CMD_SIZE - 1)))
        dev->cmd[dev->cmd_len++] = u;
}

static void
pm_tx_timer(void *priv)
{
    pc110_modem_t *dev = (pc110_modem_t *) priv;

    if (dev->out_head == dev->out_tail)
        return;
    if (serial_port_can_receive(dev->port)) {
        serial_port_receive(dev->port, dev->out[dev->out_head]);
        dev->out_head = (dev->out_head + 1) % PM_OUT_SIZE;
    }
    if (dev->out_head != dev->out_tail)
        timer_on_auto(&dev->timer, PM_BYTE_US);
}

static void
pm_dtr(UNUSED(struct serial_s *serial), int status, void *priv)
{
    pc110_modem_t *dev = (pc110_modem_t *) priv;

    /* &D2 behaviour: dropping DTR returns to the idle command state */
    if (!status) {
        dev->in_cmd = 0;
        dev->prev   = 0;
    }
}

/* MODEM_ENABLE (PLUTO 02h bit 0 = 0): on powers the modem up in its
   defaults, off drops everything it held */
void
pc110_modem_power(int on)
{
    pc110_modem_t *dev = pm_cur;

    if (!dev || (!!on == dev->power))
        return;
    dev->power    = !!on;
    dev->out_head = dev->out_tail = 0;
    dev->cmd_len  = 0;
    dev->in_cmd   = 0;
    dev->prev     = 0;
    dev->last_cmd[0] = 0;
    pm_defaults(dev);
}

static void *
pc110_modem_init(UNUSED(const device_t *info))
{
    pc110_modem_t *dev = (pc110_modem_t *) calloc(1, sizeof(pc110_modem_t));

    pm_defaults(dev);
    timer_add(&dev->timer, pm_tx_timer, dev, 0);
    /* COM1 = Super I/O UART 1 */
    dev->port = serial_attach_ex_2(0, NULL, pm_rx, pm_dtr, dev);
    pm_cur    = dev;
    return dev;
}

static void
pc110_modem_close(void *priv)
{
    pc110_modem_t *dev = (pc110_modem_t *) priv;

    if (dev->port)
        serial_port_detach(dev->port);
    if (pm_cur == dev)
        pm_cur = NULL;
    free(dev);
}

const device_t pc110_modem_device = {
    .name          = "IBM PC110 Internal Modem",
    .internal_name = "pc110_modem",
    .flags         = 0,
    .local         = 0,
    .init          = pc110_modem_init,
    .close         = pc110_modem_close,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};
