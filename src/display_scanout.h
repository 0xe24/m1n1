/* SPDX-License-Identifier: MIT */
#ifndef DISPLAY_SCANOUT_H
#define DISPLAY_SCANOUT_H

#include <stdint.h>

/* Opt-in M5 diagnostic: one isolated full-panel BGRX8888 allocation. */
struct display_scanout_conf {
    uint64_t source;
    uint64_t bytes;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint32_t reserved;
};

static inline int display_scanout_valid(const struct display_scanout_conf *c,
                                       uint64_t ram, uint64_t ram_size, uint64_t image_end,
                                       uint64_t native_fb, uint64_t native_size,
                                       uint32_t width, uint32_t height, uint32_t stride)
{
    if (!c || c->reserved || !width || !height || width > 4096 || height > 4096 ||
        c->width != width || c->height != height || c->stride != stride ||
        stride < width * 4 || (stride & 3) || !c->bytes || c->bytes > 64 * 1024 * 1024 ||
        c->bytes < (uint64_t)stride * height || ((c->source | c->bytes) & 0x3fff) ||
        c->source < image_end || c->source < ram || c->bytes > ram_size ||
        c->source - ram > ram_size - c->bytes)
        return 0;
    /* Neither allocation may overlap the existing framebuffer. */
    if (c->source >= native_fb ? c->source - native_fb < native_size :
                                native_fb - c->source < c->bytes)
        return 0;
    return 1;
}

#endif
