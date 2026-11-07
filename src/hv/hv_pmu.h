/* SPDX-License-Identifier: MIT */
#ifndef HV_PMU_H
#define HV_PMU_H
#include "types.h"
struct exc_info;
bool hv_pmu_start(bool enable);
void hv_pmu_cpu_init(void);
void hv_pmu_cpu_exit(void);
bool hv_pmu_handle_msr(struct exc_info *ctx, u64 reg, u64 rt, bool read);
bool hv_pmu_handle_debug(struct exc_info *ctx, u32 ec);
u64 hv_pmu_guest_dfr0(u64 value);
#endif
