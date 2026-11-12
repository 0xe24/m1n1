/* SPDX-License-Identifier: MIT */
#ifndef HV_VPOWER_H
#define HV_VPOWER_H

#include "types.h"

struct hv_vpower_conf {
    u64 mmio_base;
    u32 intid, pad;
};

int hv_map_vpower(const struct hv_vpower_conf *conf);
void hv_vpower_poll(void);
void hv_kbdbl_step(int dir);
bool hv_panel_step(int dir);
bool hv_panel_ready(void);

#endif
