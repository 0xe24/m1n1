/* SPDX-License-Identifier: MIT */
#ifndef AFK_RING_LAYOUT_H
#define AFK_RING_LAYOUT_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Public AFK ring layout: three equally spaced metadata blocks followed by
 * data. Older firmware uses 64-byte spacing, newer clients support multiples.
 */
static inline bool afk_ring_layout(size_t allocation, uint64_t base, uint64_t total,
                                   uint32_t data, size_t *block)
{
    if (!block || base > allocation || total > allocation - base ||
        total <= data || !data || (base & 63) || (total - data) % 3)
        return false;
    size_t step = (total - data) / 3;
    if (step < 64 || (step & (step - 1)) || data % step)
        return false;
    *block = step;
    return true;
}
#endif
