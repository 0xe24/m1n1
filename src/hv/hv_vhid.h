/* SPDX-License-Identifier: MIT */
#ifndef HV_VHID_H
#define HV_VHID_H

#include "types.h"

struct hv_vhid_conf {
    u64 mmio_base;
    u64 ram_base, ram_size;
    u32 intid, pad;
};

int hv_map_vhid(const struct hv_vhid_conf *conf);
void hv_vhid_poll(void);

#endif
