/* SPDX-License-Identifier: MIT */
/* A real BGRX8888 guest framebuffer, scanned out into the existing 10-bit panel
 * buffer. No DCP reconfiguration and no traps on individual pixel writes. */
#include "hv.h"
#include "hv_vfb.h"
#include "hv_vfb_model.h"
#include "display.h"
#include "memory.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

_Static_assert(sizeof(struct hv_vfb_conf) == 56, "vFB proxy configuration layout");
static struct {
    bool active;
    struct hv_vfb_conf conf;
    u64 next_update, interval, frames, changed_pixels, last_cycles, max_cycles;
    u32 next_row;
    u64 slices, frame_started, frame_cycles, last_frame_cycles, max_frame_cycles;
    bool direct;
} vf;

static bool range_in(u64 start, u64 bytes, u64 base, u64 size)
{
    return bytes && start >= base && bytes <= size && start - base <= size - bytes;
}

int hv_map_vfb(const struct hv_vfb_conf *config)
{
    if (!config) {
        if (vf.direct && display_set_scanout(NULL) != 0)
            return -1;
        vf.active = false;
        vf.direct = false;
        return 0;
    }
    struct hv_vfb_conf c = *config;
    struct boot_video *v = &cur_boot_args.video;
    if (vf.active || vf.direct || (v->depth & 255) != 30 || c.reserved > HV_VFB_DIRECT ||
        !c.width || !c.height ||
        c.width > v->width || c.height > v->height || c.width > 4096 || c.height > 4096 ||
        c.source_stride < c.width * 4 || c.source_stride > 65536 ||
        (c.source_stride & 3) || c.destination_stride != v->stride ||
        !c.refresh_hz || c.refresh_hz > 10 || c.bytes > 64 * SZ_1M ||
        c.bytes < (u64)c.source_stride * c.height ||
        ((c.source | c.ipa | c.bytes) & 0x3fff) || (c.destination & 3) ||
        c.source < (u64)_end || c.ipa < 0x50000000 ||
        c.ipa >= 0x60000000 || c.bytes > 0x60000000 - c.ipa ||
        !range_in(c.source, c.bytes, cur_boot_args.phys_base, cur_boot_args.mem_size) ||
        !range_in(c.destination, (u64)(c.height - 1) * c.destination_stride + c.width * 4,
                  v->base, v->stride * v->height))
        return -1;
    if (range_in(c.source, 1, v->base, v->stride * v->height) ||
        range_in(v->base, 1, c.source, c.bytes))
        return -1;

    if (c.reserved == HV_VFB_DIRECT) {
        /* Guest sees only the visible rows; the scanout allocation also
         * contains the black notch rows before that page-aligned view.
         */
        u64 offset = c.destination - v->base;
        if (c.width != v->width || c.source_stride != v->stride ||
            offset % v->stride || (offset & (SZ_16K - 1)) ||
            c.height != v->height - offset / v->stride || c.source < offset ||
            !range_in(c.source - offset, v->stride * v->height,
                      cur_boot_args.phys_base, cur_boot_args.mem_size))
            return -1;
        struct display_scanout_conf scanout = {
            .source = c.source - offset,
            .bytes = v->stride * v->height,
            .width = v->width,
            .height = v->height,
            .stride = v->stride,
        };
        /* Establish the guest mapping before changing the panel surface. */
        if (hv_map_hw(c.ipa, c.source, c.bytes) < 0 || display_set_scanout(&scanout) != 0)
            return -1;
        memset(&vf, 0, sizeof(vf));
        vf.conf = c;
        vf.direct = true;
        printf("vFB: direct BGRA %ux%u IPA %lx -> DCP RAM %lx; conversion disabled\n",
               c.width, c.height, c.ipa, c.source);
        return 0;
    }

    /* Both Windows' WC mapping and our reader use Normal-NC for this RAM.
     * Flush before changing the host attributes so old cached zeros cannot
     * hide subsequent guest writes. The allocation is page aligned/isolated. */
    mmu_map_framebuffer(c.source, c.bytes);
    if (hv_map_hw(c.ipa, c.source, c.bytes) < 0)
        return -1;
    memset(&vf, 0, sizeof(vf));
    vf.conf = c;
    vf.interval = mrs(CNTFRQ_EL0) / c.refresh_hz;
    vf.active = true;
    printf("vFB: BGRX8888 %ux%u IPA %lx -> 10-bit panel %lx, %u Hz\n", c.width,
           c.height, c.ipa, c.destination, c.refresh_hz);
    hv_vfb_poll();
    return 0;
}

void hv_vfb_poll(void)
{
    if (!vf.active)
        return;
    u64 start = mrs(CNTPCT_EL0);
    if (start < vf.next_update)
        return;
    struct hv_vfb_conf *c = &vf.conf;
    if (!vf.next_row) {
        vf.frame_started = start;
        vf.frame_cycles = 0;
    }
    /* The physical buffer is uncached. Bound each locked tick to about 1 ms
     * plus one row, rather than stopping all guest CPUs for a full scan. */
    u64 budget = mrs(CNTFRQ_EL0) / 1000;
    u64 changed = 0;
    while (vf.next_row < c->height) {
        u32 y = vf.next_row++;
        volatile u32 *src = (void *)(c->source + (u64)y * c->source_stride);
        volatile u32 *dst = (void *)(c->destination + (u64)y * c->destination_stride);
        for (u32 x = 0; x < c->width; x++) {
            u32 pixel = vfb_pixel(src[x]);
            if (dst[x] != pixel) {
                dst[x] = pixel;
                changed++;
            }
        }
        if (mrs(CNTPCT_EL0) - start >= budget)
            break;
    }
    sysop("dsb sy");
    u64 end = mrs(CNTPCT_EL0);
    vf.slices++;
    vf.changed_pixels += changed;
    vf.last_cycles = end - start;
    if (vf.last_cycles > vf.max_cycles)
        vf.max_cycles = vf.last_cycles;
    vf.frame_cycles += vf.last_cycles;
    if (vf.next_row == c->height) {
        vf.frames++;
        vf.next_row = 0;
        vf.last_frame_cycles = vf.frame_cycles;
        if (vf.frame_cycles > vf.max_frame_cycles)
            vf.max_frame_cycles = vf.frame_cycles;
        vf.next_update = vf.frame_started + vf.interval;
    }
}
