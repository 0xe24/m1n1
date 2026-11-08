/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef SMC_H
#define SMC_H

#include "asc.h"
#include "rtkit.h"
#include "types.h"

typedef struct smc_dev smc_dev_t;

int smc_write_u32(smc_dev_t *smc, u32 key, u32 value);

smc_dev_t *smc_init(void);
smc_dev_t *smc_shared(void);
int smc_read(smc_dev_t *smc, u32 key, void *buf, u32 size);
extern u32 smc_notifications, smc_last_notification;
void smc_shutdown(smc_dev_t *smc);

#endif
