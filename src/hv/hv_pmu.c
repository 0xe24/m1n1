/* SPDX-License-Identifier: MIT */
/* M5 removed the M1/M2 architectural PMU trap controls. Trap VBAR writes instead,
 * and reserve the last three debug comparators at the AArch64 synchronous entries.
 * An undefined PMU instruction is emulated before the guest vector executes.
 * Other exceptions execute their original vector, stepping once to restore comparators. */
#include <string.h>
#include "hv.h"
#include "hv_pmu.h"
#include "hv_pmu_model.h"
#include "smp.h"
#include "utils.h"

#define FGT_VBAR BIT(38)
#define MDSCR_SS BIT(0)
#define MDSCR_MONITOR (BIT(15) | BIT(13))
#define BCR_ENABLE (1U | (3U << 1) | (15U << 5))
#define SYS_FGT_WRITE sys_reg(3, 4, 1, 1, 5)
#define SYS_VBAR_GUEST sys_reg(3, 5, 12, 0, 0)
#define SYS_ELR_GUEST sys_reg(3, 5, 4, 0, 1)
#define SYS_SPSR_GUEST sys_reg(3, 5, 4, 0, 0)
#define SYS_ESR_GUEST sys_reg(3, 5, 5, 2, 0)
#define BVR(n) sys_reg(2, 0, 0, n, 4)
#define BCR(n) sys_reg(2, 0, 0, n, 5)

static bool enabled;
static struct {
    struct hv_pmu_model model;
    u64 vbar, saved_mdscr;
    u64 initial_fgt, initial_mdcr, initial_mdscr, initial_bvr[3], initial_bcr[3];
    bool active, stepping, saved_ss, reported;
} state[MAX_CPUS];
#define CURRENT state[smp_id()]

static void comparators(bool on)
{
    u64 v = CURRENT.vbar;
    msr(BVR(3), v);
    msr(BVR(4), v + 0x200);
    msr(BVR(5), v + 0x400);
    msr(BCR(3), on && v ? BCR_ENABLE : 0);
    msr(BCR(4), on && v ? BCR_ENABLE : 0);
    msr(BCR(5), on && v ? BCR_ENABLE : 0);
    sysop("isb");
}

void hv_pmu_cpu_init(void)
{
    if (!enabled)
        return;
    CURRENT.initial_fgt = mrs(SYS_FGT_WRITE);
    CURRENT.initial_mdcr = mrs(MDCR_EL2);
    CURRENT.initial_mdscr = mrs(MDSCR_EL1);
    CURRENT.initial_bvr[0] = mrs(BVR(3));
    CURRENT.initial_bvr[1] = mrs(BVR(4));
    CURRENT.initial_bvr[2] = mrs(BVR(5));
    CURRENT.initial_bcr[0] = mrs(BCR(3));
    CURRENT.initial_bcr[1] = mrs(BCR(4));
    CURRENT.initial_bcr[2] = mrs(BCR(5));
    CURRENT.active = true;
    msr(SYS_FGT_WRITE, mrs(SYS_FGT_WRITE) | FGT_VBAR);
    msr(MDCR_EL2, mrs(MDCR_EL2) | 0xf00);
    msr(MDSCR_EL1, mrs(MDSCR_EL1) | MDSCR_MONITOR);
    CURRENT.model.control = 1;
    CURRENT.model.enabled = PM_CYCLE;
    CURRENT.model.epoch = mrs(CNTPCT_EL0);
    comparators(false);
}

void hv_pmu_cpu_exit(void)
{
    if (!CURRENT.active)
        return;
    comparators(false);
    msr(SYS_FGT_WRITE, CURRENT.initial_fgt);
    msr(MDCR_EL2, CURRENT.initial_mdcr);
    msr(MDSCR_EL1, CURRENT.initial_mdscr);
    msr(BVR(3), CURRENT.initial_bvr[0]);
    msr(BVR(4), CURRENT.initial_bvr[1]);
    msr(BVR(5), CURRENT.initial_bvr[2]);
    msr(BCR(3), CURRENT.initial_bcr[0]);
    msr(BCR(4), CURRENT.initial_bcr[1]);
    msr(BCR(5), CURRENT.initial_bcr[2]);
    CURRENT.active = CURRENT.stepping = false;
    sysop("isb");
}

bool hv_pmu_start(bool enable)
{
    hv_pmu_cpu_exit();
    enabled = enable;
    if (!enabled)
        return true;
    if (FIELD_GET(GENMASK(15, 12), mrs(ID_AA64DFR0_EL1)) < 5) {
        enabled = false;
        printf("vPMU: need six hardware breakpoints\n");
        return false;
    }
    memset(state, 0, sizeof(state));
    hv_pmu_cpu_init();
    if (!(mrs(SYS_FGT_WRITE) & FGT_VBAR)) {
        hv_pmu_cpu_exit();
        enabled = false;
        printf("vPMU: VBAR write trap unavailable\n");
        return false;
    }
    printf("vPMU: clock-backed cycle counter, VBAR traps and debug slots 3..5\n");
    return true;
}

u64 hv_pmu_guest_dfr0(u64 value)
{
    if (!enabled)
        return value;
    value &= ~(GENMASK(11, 8) | GENMASK(15, 12));
    return value | (1UL << 8) | (2UL << 12); /* PMUv3, three public breakpoints */
}

static u64 dbg_shadow[MAX_CPUS][16][4];
static u64 dbg_osdlr[MAX_CPUS];

bool hv_pmu_handle_msr(struct exc_info *ctx, u64 reg, u64 rt, bool read)
{
    if (!enabled)
        return false;
    switch (reg) {
        case SYSREG_ISS(sys_reg(3, 0, 12, 0, 0)): /* VBAR_EL1 */
            if (read) {
                if (rt != 31)
                    ctx->regs[rt] = CURRENT.vbar;
            } else {
                CURRENT.vbar = (rt == 31 ? 0 : ctx->regs[rt]) & ~0x7ffUL;
                msr(SYS_VBAR_GUEST, CURRENT.vbar);
                comparators(true);
            }
            return true;
        case SYSREG_ISS(BVR(3)):
        case SYSREG_ISS(BVR(4)):
        case SYSREG_ISS(BVR(5)):
        case SYSREG_ISS(BCR(3)):
        case SYSREG_ISS(BCR(4)):
        case SYSREG_ISS(BCR(5)):
            if (read && rt != 31)
                ctx->regs[rt] = 0;
            return true; /* Private comparators are not guest debug registers. */
        case SYSREG_ISS(sys_reg(2, 0, 1, 1, 4)): /* OSLSR_EL1: real value */
            if (read && rt != 31)
                ctx->regs[rt] = mrs(sys_reg(2, 0, 1, 1, 4));
            return read;
        case SYSREG_ISS(sys_reg(2, 0, 1, 0, 4)): /* OSLAR_EL1 (WO): OS lock is not emulated */
            return !read;
        case SYSREG_ISS(sys_reg(2, 0, 1, 3, 4)): /* OSDLR_EL1 */
            if (read && rt != 31)
                ctx->regs[rt] = dbg_osdlr[smp_id()];
            else if (!read)
                dbg_osdlr[smp_id()] = rt == 31 ? 0 : ctx->regs[rt] & 1;
            return true;
        default:
            break;
    }

    /* DBG{B,W}{V,C}R<n>_EL1 (op0 2, op1 0, CRn 0, CRm n, op2 4..7): guest debug comparators
     * are shadowed, never programmed into hardware (same as the host proxy's shadow regs, but
     * without a USB round trip: each new CPU probes all 16 of them at startup). */
    if (FIELD_GET(ESR_ISS_MSR_OP0, reg) == 2 && FIELD_GET(ESR_ISS_MSR_OP1, reg) == 0 &&
        FIELD_GET(ESR_ISS_MSR_CRn, reg) == 0 && FIELD_GET(ESR_ISS_MSR_OP2, reg) >= 4) {
        u64 *slot = &dbg_shadow[smp_id()][FIELD_GET(ESR_ISS_MSR_CRm, reg)]
                               [FIELD_GET(ESR_ISS_MSR_OP2, reg) - 4];
        if (read) {
            if (rt != 31)
                ctx->regs[rt] = *slot;
        } else {
            *slot = rt == 31 ? 0 : ctx->regs[rt];
        }
        return true;
    }
    return false;
}

bool hv_pmu_handle_debug(struct exc_info *ctx, u32 ec)
{
    if (!enabled)
        return false;
    if (ec == ESR_EC_SSTEP_LOWER && CURRENT.stepping) {
        CURRENT.stepping = false;
        ctx->spsr = (ctx->spsr & ~SPSR_SS) | (CURRENT.saved_ss ? SPSR_SS : 0);
        msr(MDSCR_EL1, CURRENT.saved_mdscr);
        comparators(true);
        return true;
    }
    if (ec != ESR_EC_BKPT_LOWER || !CURRENT.vbar ||
        (ctx->elr != CURRENT.vbar && ctx->elr != CURRENT.vbar + 0x200 &&
         ctx->elr != CURRENT.vbar + 0x400))
        return false;

    u64 fault_esr = mrs(SYS_ESR_GUEST);
    u64 fault_pc = mrs(SYS_ELR_GUEST);
    u64 original_spsr = mrs(SYS_SPSR_GUEST);
    if ((fault_esr & (ESR_EC | ESR_IL)) == ESR_IL && !(fault_pc & 3) &&
        fault_pc <= ~0UL - 4) {
        u64 pa = hv_translate(fault_pc, false, false, NULL);
        u64 insn = 0;
        struct exc_info probe = *ctx;
        if (pa && hv_pa_read(&probe, pa, &insn, 2) &&
            ((insn & 0xffe00000) == 0xd5200000 || (insn & 0xffe00000) == 0xd5000000)) {
            bool read = insn & BIT(21);
            u32 rt = insn & 31;
            u64 value = rt == 31 ? 0 : ctx->regs[rt];
            u16 reg = (insn >> 5) & 0xffff;
            bool allowed = (original_spsr & SPSR_M) != SPSR_M_EL0 ||
                           (CURRENT.model.user & 1) ||
                           (read && reg == PMREG(3, 9, 13, 0) && (CURRENT.model.user & 4));
            if (allowed && pmu_access(&CURRENT.model, reg, read, &value, mrs(CNTPCT_EL0))) {
                if (read && rt != 31)
                    ctx->regs[rt] = value;
                ctx->spsr = original_spsr;
                ctx->elr = fault_pc + 4;
                if (!CURRENT.reported) {
                    CURRENT.reported = true;
                    printf("vPMU: CPU %d emulated PMU instruction at 0x%lx\n", smp_id(), fault_pc);
                }
                return true;
            }
        }
    }

    /* Execute the untouched guest vector once, then reinstate our comparators. */
    CURRENT.saved_mdscr = mrs(MDSCR_EL1);
    CURRENT.saved_ss = ctx->spsr & SPSR_SS;
    CURRENT.stepping = true;
    comparators(false);
    msr(MDSCR_EL1, CURRENT.saved_mdscr | MDSCR_SS | MDSCR_MONITOR);
    ctx->spsr |= SPSR_SS;
    return true;
}
