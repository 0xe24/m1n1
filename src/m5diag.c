/* SPDX-License-Identifier: MIT */

#include "m5diag.h"

#ifdef M5DIAG

#include "utils.h"

extern struct boot_args cur_boot_args;

#define BAR_HEIGHT 60
#define BAR_GAP    8

/* rgb in 8-bit components, converted to the framebuffer format */
static u32 pixel(struct boot_args *ba, u32 r, u32 g, u32 b)
{
    if ((ba->video.depth & 0xff) == 32)
        return b | (g << 8) | (r << 16);
    else /* 30bpp x2r10g10b10, as in fb.c */
        return (b << 2) | (g << 12) | (r << 22);
}

static u32 slot_color(struct boot_args *ba, int slot)
{
    switch (slot) {
        case M5D_UART_TIMEOUT:
        case M5D_DOCK_TIMEOUT:
            return pixel(ba, 0xff, 0xc0, 0x00); /* amber */
        case M5D_SKIPPED:
            return pixel(ba, 0xff, 0x00, 0xff); /* magenta */
        case M5D_REBOOT:
            return pixel(ba, 0xff, 0x00, 0x00); /* red */
        default:
            /* alternate so adjacent bars are distinguishable */
            return (slot & 1) ? pixel(ba, 0x00, 0xff, 0xff) : pixel(ba, 0x00, 0xff, 0x00);
    }
}

void m5diag_bar_ba(struct boot_args *ba, int slot)
{
    u64 base = ba->video.base;
    u64 stride = ba->video.stride; /* bytes per line */
    u64 width = ba->video.width;
    u64 height = ba->video.height;

    if (!base || !stride || !width || !height)
        return;

    u64 y0 = (u64)slot * (BAR_HEIGHT + BAR_GAP);
    if (y0 + BAR_HEIGHT > height)
        return;

    u32 c = slot_color(ba, slot);
    for (u64 y = y0; y < y0 + BAR_HEIGHT; y++) {
        volatile u32 *line = (volatile u32 *)(base + y * stride);
        for (u64 x = 0; x < width; x++)
            line[x] = c;
        /* clean to PoC: after mmu_init the framebuffer is mapped cacheable */
        for (u64 off = 0; off < width * 4; off += 64)
            __asm__ volatile("dc civac, %0" ::"r"((u64)line + off) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

void m5diag_bar(int slot)
{
    m5diag_bar_ba(&cur_boot_args, slot);
}

void m5diag_halt(int slot)
{
    m5diag_bar(slot);
    /* busy loop: WFI/WFE may lose core state on M4+ */
    while (1)
        __asm__ volatile("" ::: "memory");
}

#endif
