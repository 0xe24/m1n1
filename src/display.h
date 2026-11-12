/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef DISPLAY_H
#define DISPLAY_H

#include "dcp.h"
#include "types.h"
#include "display_scanout.h"

typedef enum _dcp_shutdown_mode {
    DCP_QUIESCED = 0,
    DCP_SLEEP_IF_EXTERNAL = 1,
    DCP_SLEEP = 2,
} dcp_shutdown_mode;

extern bool display_is_external;

int display_init(void);
int display_start_dcp(void);
int display_configure(const char *config);
int display_set_scanout(const struct display_scanout_conf *config);
int display_set_brightness(u32 nits);
int display_brightness_start(u32 nits);
int display_brightness_poll(int *result);
int display_idle_poll(void);
void display_shutdown(dcp_shutdown_mode mode);
const display_config_t *display_get_config(void);

#endif
