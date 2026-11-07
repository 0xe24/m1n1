/* SPDX-License-Identifier: MIT */
#ifndef HV_PMU_MODEL_H
#define HV_PMU_MODEL_H
#include "types.h"

/* Minimal PMUv3 with a 64-bit cycle counter, no programmable event counters.
 * The clock is supplied by the caller. No physical Apple PMU registers are touched. */
struct hv_pmu_model {
    u64 value, epoch;
    u32 control, enabled, user, interrupt, filter, selector;
};
#define PMREG(op1, crn, crm, op2) ((3U << 14) | ((op1) << 11) | ((crn) << 7) | ((crm) << 3) | (op2))
#define PM_CYCLE (1U << 31)

static u64 pmu_count(const struct hv_pmu_model *m, u64 now)
{
    if (!(m->control & 1) || !(m->enabled & PM_CYCLE))
        return m->value;
    return m->value + ((now - m->epoch) >> ((m->control & 8) ? 6 : 0));
}

static bool pmu_access(struct hv_pmu_model *m, u16 reg, bool read, u64 *value, u64 now)
{
    u64 count = pmu_count(m, now);
    u32 v = *value;
    switch (reg) {
        case PMREG(3, 9, 12, 0): /* PMCR: E, D; long cycle counter always enabled */
            if (read) {
                *value = m->control | (1U << 6); /* N=0 */
            } else {
                m->value = (v & 4) ? 0 : count;
                m->epoch = now;
                m->control = v & 9;
            }
            return true;
        case PMREG(3, 9, 13, 0): /* PMCCNTR */
            if (read)
                *value = count;
            else {
                m->value = *value;
                m->epoch = now;
            }
            return true;
        case PMREG(3, 9, 12, 1): /* PMCNTENSET */
        case PMREG(3, 9, 12, 2): /* PMCNTENCLR */
            if (read)
                *value = m->enabled;
            else {
                m->value = count;
                m->epoch = now;
                if (reg == PMREG(3, 9, 12, 1))
                    m->enabled |= v & PM_CYCLE;
                else
                    m->enabled &= ~v;
            }
            return true;
        case PMREG(0, 9, 14, 1): /* PMINTENSET */
        case PMREG(0, 9, 14, 2): /* PMINTENCLR */
            if (read)
                *value = m->interrupt;
            else if (reg == PMREG(0, 9, 14, 1))
                m->interrupt |= v & PM_CYCLE;
            else
                m->interrupt &= ~v;
            return true;
        case PMREG(3, 9, 14, 0): /* PMUSERENR */
            if (read)
                *value = m->user;
            else
                m->user = v & 15;
            return true;
        case PMREG(3, 14, 15, 7): /* PMCCFILTR */
            if (read)
                *value = m->filter;
            else
                m->filter = v;
            return true;
        case PMREG(3, 9, 12, 5): /* PMSELR */
            if (read)
                *value = m->selector;
            else
                m->selector = v & 31;
            return true;
        case PMREG(3, 9, 12, 3): /* PMOVSCLR */
        case PMREG(3, 9, 12, 4): /* PMSWINC */
        case PMREG(3, 9, 12, 6): /* PMCEID0 */
        case PMREG(3, 9, 12, 7): /* PMCEID1 */
        case PMREG(3, 9, 13, 1): /* PMXEVTYPER */
        case PMREG(3, 9, 13, 2): /* PMXEVCNTR */
        case PMREG(3, 9, 14, 3): /* PMOVSSET */
            if (read)
                *value = 0;
            return true;
        default:
            /* Direct event-counter/type registers: no event counters exist (PMCR.N=0). */
            if ((reg & 7) != 7 &&
                ((reg >= PMREG(3, 14, 8, 0) && reg <= PMREG(3, 14, 11, 6)) ||
                 (reg >= PMREG(3, 14, 12, 0) && reg <= PMREG(3, 14, 15, 6)))) {
                if (read)
                    *value = 0;
                return true;
            }
            return false;
    }
}
#endif
