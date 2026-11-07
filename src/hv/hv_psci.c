/* SPDX-License-Identifier: MIT */

/*
 * PSCI 1.1 (and the WFI trap) for guests that expect firmware-provided CPU power management,
 * i.e. Windows. Apple Silicon has no EL3, so the hypervisor is the PSCI implementation.
 * Conduit: HVC #0, plus SMC trapped through HCR_EL2.TSC.
 */

#include <string.h>

#include "arm_cpu_regs.h"
#include "exception.h"
#include "hv.h"
#include "smp.h"
#include "utils.h"

#define PSCI_VERSION           0x84000000
#define PSCI_CPU_SUSPEND_32    0x84000001
#define PSCI_CPU_SUSPEND_64    0xc4000001
#define PSCI_CPU_OFF           0x84000002
#define PSCI_CPU_ON_32         0x84000003
#define PSCI_CPU_ON_64         0xc4000003
#define PSCI_AFFINITY_INFO_32  0x84000004
#define PSCI_AFFINITY_INFO_64  0xc4000004
#define PSCI_MIGRATE_INFO_TYPE 0x84000006
#define PSCI_SYSTEM_OFF        0x84000008
#define PSCI_SYSTEM_RESET      0x84000009
#define PSCI_FEATURES          0x8400000a
#define SMCCC_VERSION          0x80000000
#define SMCCC_ARCH_FEATURES    0x80000001

#define PSCI_RET_SUCCESS          0
#define PSCI_RET_NOT_SUPPORTED    -1
#define PSCI_RET_INVALID_PARAMS   -2
#define PSCI_RET_ALREADY_ON       -4
#define PSCI_RET_ON_PENDING       -5
#define PSCI_RET_INTERNAL_FAILURE -6

#define MPIDR_AFF_MASK 0xff00ffffffUL

#define ISR_F BIT(6)
#define ISR_I BIT(7)

/* SPSR for a CPU_ON entry: EL1h, DAIF masked */
#define PSCI_ENTRY_SPSR 0x3c5

enum psci_cpu_state {
    PSCI_STATE_OFF = 0, // never started or parked by CPU_OFF
    PSCI_STATE_ON,
    PSCI_STATE_ON_PENDING, // parked, CPU_ON issued, not yet back in the guest
};

extern u64 hv_cpus_in_guest;
extern spinlock_t bhl;

bool hv_psci_enabled = false;
static bool psci_pause_on_reset;

static volatile enum psci_cpu_state psci_state[MAX_CPUS];
static volatile u64 psci_entry[MAX_CPUS];
static volatile u64 psci_context[MAX_CPUS];
static volatile bool psci_parked[MAX_CPUS]; // CPU is spinning in hv_psci_park()
static u64 psci_start_regs[MAX_CPUS][4];    // hv_start_secondary() reads these asynchronously

void hv_psci_set_enabled(u64 flags)
{
    hv_psci_enabled = flags & 1;
    psci_pause_on_reset = flags & 2;
}

void hv_psci_start(void)
{
    for (int i = 0; i < MAX_CPUS; i++) {
        psci_state[i] = PSCI_STATE_OFF;
        psci_parked[i] = false;
    }
    psci_state[boot_cpu_idx] = PSCI_STATE_ON;
}

static int psci_find_cpu(u64 mpidr)
{
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!smp_is_alive(i) && i != boot_cpu_idx)
            continue;
        if ((smp_get_mpidr(i) & MPIDR_AFF_MASK) == (mpidr & MPIDR_AFF_MASK))
            return i;
    }
    return -1;
}

/* Weak hook for the vGIC: does this vCPU have a deliverable virtual interrupt? */
__attribute__((weak)) bool hv_psci_vcpu_pending(int cpu)
{
    (void)cpu;
    return false;
}

/*
 * Idle until something could be pending for this CPU: a physical IRQ/FIQ (AIC, VM timer FIQ,
 * fast IPI, HV tick), an already injected virtual FIQ, or an HV exit request. Never executes
 * WFI: on M4/M5 WFI may power-gate the core and lose its state.
 */
void hv_psci_idle(void)
{
    int cpu = smp_id();

    while (1) {
        if (mrs(ISR_EL1) & (ISR_F | ISR_I))
            break;
        if (mrs(HCR_EL2) & (HCR_VF | HCR_VI))
            break;
        if (hv_cpu_should_exit(cpu))
            break;
        if (hv_psci_vcpu_pending(cpu))
            break;
        sysop("yield");
    }
}

void hv_psci_reset_cpu_state(void)
{
    /* CPU_ON must enter with translation and caches disabled, including the
     * first start. EL1 state inherited from firmware is not a PSCI reset state. */
    msr(SYS_SCTLR_EL12, mrs(SYS_SCTLR_EL12) & ~(SCTLR_M | SCTLR_C | SCTLR_I));
    msr(CNTP_CTL_EL02, 0);
    msr(CNTV_CTL_EL02, 0);
    sysop("isb");
}

/*
 * CPU_OFF: stay in EL2 (no locks held) until CPU_ON names this CPU again, then enter the guest
 * at the new entry point with a fresh EL1 state.
 */
static void hv_psci_park(struct exc_info *ctx)
{
    int cpu = smp_id();

    psci_parked[cpu] = true;
    // A parked CPU is not in the guest: don't make HV rendezvous (proxy entry) wait for it
    __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(cpu), __ATOMIC_ACQUIRE);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);

    while (psci_state[cpu] != PSCI_STATE_ON_PENDING)
        sysop("yield");

    __atomic_thread_fence(__ATOMIC_SEQ_CST);

    hv_psci_reset_cpu_state();

    memset(ctx->regs, 0, sizeof(u64) * 31);
    ctx->regs[0] = psci_context[cpu];
    ctx->elr = psci_entry[cpu];
    ctx->spsr = PSCI_ENTRY_SPSR;
    hv_set_elr(ctx->elr);
    hv_set_spsr(ctx->spsr);

    psci_parked[cpu] = false;
    psci_state[cpu] = PSCI_STATE_ON;

    // Re-enter the guest only when no other CPU holds the HV (e.g. sits in the proxy)
    spin_lock(&bhl);
    spin_unlock(&bhl);
    __atomic_or_fetch(&hv_cpus_in_guest, BIT(cpu), __ATOMIC_ACQUIRE);
}

static s64 psci_cpu_on(u64 mpidr, u64 entry, u64 context)
{
    int cpu = psci_find_cpu(mpidr);

    if (cpu < 0) {
        printf("PSCI: CPU_ON invalid MPIDR 0x%lx\n", mpidr);
        return PSCI_RET_INVALID_PARAMS;
    }
    if (entry & 3)
        return PSCI_RET_INVALID_PARAMS;

    switch (psci_state[cpu]) {
        case PSCI_STATE_ON:
            printf("PSCI: CPU_ON CPU %d (MPIDR 0x%lx) already on, caller CPU %d\n", cpu,
                   mpidr, smp_id());
            return PSCI_RET_ALREADY_ON;
        case PSCI_STATE_ON_PENDING:
            return PSCI_RET_ON_PENDING;
        case PSCI_STATE_OFF:
            break;
    }

    psci_entry[cpu] = entry;
    psci_context[cpu] = context;

    if (psci_parked[cpu]) {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        psci_state[cpu] = PSCI_STATE_ON_PENDING;
        return PSCI_RET_SUCCESS;
    }

    if (!smp_is_alive(cpu)) {
        printf("PSCI: CPU %d (MPIDR 0x%lx) is not available\n", cpu, mpidr);
        return PSCI_RET_INTERNAL_FAILURE;
    }

    psci_start_regs[cpu][0] = context;
    psci_start_regs[cpu][1] = 0;
    psci_start_regs[cpu][2] = 0;
    psci_start_regs[cpu][3] = 0;
    psci_state[cpu] = PSCI_STATE_ON;
    hv_start_secondary(cpu, (void *)entry, psci_start_regs[cpu]);
    return PSCI_RET_SUCCESS;
}

static s64 psci_affinity_info(u64 mpidr, u64 level)
{
    if (level != 0)
        return PSCI_RET_INVALID_PARAMS;

    int cpu = psci_find_cpu(mpidr);
    if (cpu < 0)
        return PSCI_RET_INVALID_PARAMS;

    switch (psci_state[cpu]) {
        case PSCI_STATE_ON:
            return 0;
        case PSCI_STATE_ON_PENDING:
            return 2;
        default:
            return 1;
    }
}

static s64 psci_features(u32 fn)
{
    switch (fn) {
        case PSCI_VERSION:
        case PSCI_CPU_SUSPEND_32:
        case PSCI_CPU_SUSPEND_64:
        case PSCI_CPU_OFF:
        case PSCI_CPU_ON_32:
        case PSCI_CPU_ON_64:
        case PSCI_AFFINITY_INFO_32:
        case PSCI_AFFINITY_INFO_64:
        case PSCI_MIGRATE_INFO_TYPE:
        case PSCI_SYSTEM_OFF:
        case PSCI_SYSTEM_RESET:
        case PSCI_FEATURES:
        case SMCCC_VERSION:
            return 0;
        default:
            return PSCI_RET_NOT_SUPPORTED;
    }
}

static inline u64 psci_arg(struct exc_info *ctx, int n, bool is32)
{
    return is32 ? (ctx->regs[n] & 0xffffffff) : ctx->regs[n];
}

/*
 * Lock-free part, called before the big HV lock is taken: calls that may block this CPU
 * (CPU_OFF, CPU_SUSPEND) and the trivial ones. Returns false to fall through to
 * hv_psci_handle() under the lock.
 */
bool hv_psci_handle_unlocked(struct exc_info *ctx)
{
    if (!hv_psci_enabled)
        return false;

    u32 fn = ctx->regs[0];
    s64 ret;

    switch (fn) {
        case PSCI_VERSION:
            ret = 0x10001; // 1.1
            break;
        case SMCCC_VERSION:
            ret = 0x10001; // SMCCC 1.1
            break;
        case SMCCC_ARCH_FEATURES:
            ret = PSCI_RET_NOT_SUPPORTED;
            break;
        case PSCI_FEATURES:
            ret = psci_features(ctx->regs[1]);
            break;
        case PSCI_MIGRATE_INFO_TYPE:
            ret = 2; // trusted OS not present
            break;
        case PSCI_CPU_SUSPEND_32:
        case PSCI_CPU_SUSPEND_64:
            // Only standby states are advertised: behave like WFI
            hv_psci_idle();
            ret = PSCI_RET_SUCCESS;
            break;
        case PSCI_CPU_OFF:
            if (smp_id() == boot_cpu_idx) {
                // Keep the boot CPU: it runs the HV tick/proxy. Report a denial.
                ret = PSCI_RET_INTERNAL_FAILURE;
                break;
            }
            psci_state[smp_id()] = PSCI_STATE_OFF;
            hv_psci_park(ctx);
            return true; // ELR/SPSR/regs already set up for the new entry point
        default:
            return false;
    }

    ctx->regs[0] = ret;
    return true;
}

/* Locked part: CPU_ON (uses hv_start_secondary), AFFINITY_INFO, SYSTEM_* */
bool hv_psci_handle(struct exc_info *ctx)
{
    if (!hv_psci_enabled)
        return false;

    u32 fn = ctx->regs[0];
    bool is32 = !(fn & 0x40000000);
    s64 ret;

    switch (fn) {
        case PSCI_CPU_ON_32:
        case PSCI_CPU_ON_64:
            ret =
                psci_cpu_on(psci_arg(ctx, 1, is32), psci_arg(ctx, 2, is32), psci_arg(ctx, 3, is32));
            break;
        case PSCI_AFFINITY_INFO_32:
        case PSCI_AFFINITY_INFO_64:
            ret = psci_affinity_info(psci_arg(ctx, 1, is32), psci_arg(ctx, 2, is32));
            break;
        case PSCI_SYSTEM_RESET:
            printf("PSCI: SYSTEM_RESET from CPU %d\n", smp_id());
            if (psci_pause_on_reset) {
                printf("PSCI: reset paused for host inspection\n");
                return false;
            }
            hv_vnvme_shutdown();
            iodev_console_flush();
            reboot();
        case PSCI_SYSTEM_OFF:
            // No safe way to cut power from here; let the host decide (proxy shows x0)
            printf("PSCI: SYSTEM_OFF from CPU %d\n", smp_id());
            return false;
        default:
            // 0x84000050..: Arm TRNG ABI, probed by edk2's RngDxe
            if ((fn & ~0x4000000fU) != 0x84000050)
                printf("PSCI: unsupported function 0x%x\n", fn);
            ret = PSCI_RET_NOT_SUPPORTED;
            break;
    }

    ctx->regs[0] = ret;
    return true;
}

/* Trapped WFI/WFE (HCR_EL2.TWI): idle in EL2 instead. */
bool hv_psci_handle_wfx(struct exc_info *ctx)
{
    (void)ctx;

    if (!hv_psci_enabled)
        return false;

    hv_psci_idle();
    return true;
}
