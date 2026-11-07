/* SPDX-License-Identifier: MIT */
#ifndef HV_VFB_MODEL_H
#define HV_VFB_MODEL_H
#include <stdint.h>

/* Expand BGRX8888 to the panel's X2R10G10B10, replicating the high bits. */
static inline uint32_t vfb_pixel(uint32_t pixel)
{
    uint32_t b = pixel & 255, g = (pixel >> 8) & 255, r = (pixel >> 16) & 255;
    return ((r << 2) | (r >> 6)) << 20 | ((g << 2) | (g >> 6)) << 10 |
           (b << 2) | (b >> 6);
}
#endif
