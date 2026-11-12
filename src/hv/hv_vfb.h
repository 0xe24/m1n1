/* SPDX-License-Identifier: MIT */
#ifndef HV_VFB_H
#define HV_VFB_H
#include "types.h"

/* Trusted host configuration; source RAM is separately allocated by the host.
 * The destination is restricted to the framebuffer described by boot_args. */
struct hv_vfb_conf {
    u64 source, ipa, destination, bytes;
    u32 width, height, source_stride, destination_stride, refresh_hz, reserved;
};
#define HV_VFB_DIRECT 1U /* reserved=1 selects DCP scanout; zero retains conversion. */
int hv_map_vfb(const struct hv_vfb_conf *conf);
void hv_vfb_poll(void);
#endif
