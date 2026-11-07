/* SPDX-License-Identifier: MIT */

/*
 * Minimal NS16550A emulation for guests that need a standard UART (UEFI ArmVirt "ns16550a",
 * Windows SPCR/DBG2). Byte registers, stride 1. Polled only (no interrupt yet). Data goes to the
 * USB vUART iodev, the same channel as m1n1's Samsung vUART (/dev/m1n1-sec on the host).
 */

#include "hv.h"
#include "iodev.h"
#include "utils.h"

#define UART_RBR_THR 0 // DLAB=0: RX/TX; DLAB=1: DLL
#define UART_IER     1 // DLAB=1: DLM
#define UART_IIR_FCR 2
#define UART_LCR     3
#define UART_MCR     4
#define UART_LSR     5
#define UART_MSR     6
#define UART_SCR     7

#define LCR_DLAB BIT(7)
#define LSR_DR   BIT(0)
#define LSR_THRE BIT(5)
#define LSR_TEMT BIT(6)
#define IIR_NONE 0x01
#define IIR_FIFO 0xc0
#define FCR_FIFO BIT(0)
#define MSR_IDLE 0xb0 // DCD | DSR | CTS

static u8 ier, lcr, mcr, scr, fcr, dll = 1, dlm;
static u64 uart_base;

static bool handle_uart16550(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    UNUSED(width);

    u32 reg = (addr - uart_base) & 7;

    if (write) {
        u8 v = *val;
        switch (reg) {
            case UART_RBR_THR:
                if (lcr & LCR_DLAB) {
                    dll = v;
                } else if (iodev_can_write(IODEV_USB_VUART)) {
                    iodev_write(IODEV_USB_VUART, &v, 1);
                }
                break;
            case UART_IER:
                if (lcr & LCR_DLAB)
                    dlm = v;
                else
                    ier = v & 0x0f;
                break;
            case UART_IIR_FCR:
                fcr = v;
                break;
            case UART_LCR:
                lcr = v;
                break;
            case UART_MCR:
                mcr = v;
                break;
            case UART_SCR:
                scr = v;
                break;
        }
        return true;
    }

    switch (reg) {
        case UART_RBR_THR:
            if (lcr & LCR_DLAB) {
                *val = dll;
            } else {
                u8 c = 0;
                if (iodev_can_read(IODEV_USB_VUART))
                    iodev_read(IODEV_USB_VUART, &c, 1);
                *val = c;
            }
            break;
        case UART_IER:
            *val = (lcr & LCR_DLAB) ? dlm : ier;
            break;
        case UART_IIR_FCR:
            *val = IIR_NONE | ((fcr & FCR_FIFO) ? IIR_FIFO : 0);
            break;
        case UART_LCR:
            *val = lcr;
            break;
        case UART_MCR:
            *val = mcr;
            break;
        case UART_LSR:
            iodev_handle_events(IODEV_USB_VUART);
            *val = LSR_THRE | LSR_TEMT | (iodev_can_read(IODEV_USB_VUART) ? LSR_DR : 0);
            break;
        case UART_MSR:
            *val = MSR_IDLE;
            break;
        case UART_SCR:
            *val = scr;
            break;
    }
    return true;
}

int hv_map_uart16550(u64 base)
{
    uart_base = base;
    lcr = 0x03; // 8N1
    return hv_map_hook(base, handle_uart16550, 0x4000);
}
