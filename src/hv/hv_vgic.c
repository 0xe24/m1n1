/* SPDX-License-Identifier: MIT */

/*
 * GICv3 emulation for guests that need a GIC (Windows) on Apple Silicon (AIC).
 *
 * The CPU half exists in hardware: Apple cores implement the GICv3 virtual CPU interface
 * (ICH_*_EL2 list registers, guest ICV_* accesses). The distributor and redistributors are
 * emulated here as MMIO hooks. Interrupt sources:
 *  - AIC hardware IRQs, taken at EL2 (HCR_EL2.IMO), mapped to SPIs by a table set up by the host
 *    (AIC numbers go far beyond the 988 SPIs). Treated as level: the AIC masks a source on ack,
 *    and we unmask it once the guest has deactivated the virtual interrupt.
 *  - Guest EL1 virtual/physical timers (Apple VM-timer FIQ) as level PPIs 27 / 30.
 *  - SGIs written by the guest to ICC_SGI1R_EL1 (trapped with IMO).
 *
 * List registers are rebuilt on every return to the guest (hv_vgic_flush, from
 * hv_update_fiq); a CPU that needs a refill is kicked with a fast IPI. Guest EOIs of
 * interrupts that need follow-up raise the vGIC maintenance interrupt, which arrives as an FIQ
 * on Apple cores and therefore also goes through hv_update_fiq.
 */

#include <string.h>

#include "aic.h"
#include "aic_regs.h"
#include "arm_cpu_regs.h"
#include "cpu_regs.h"
#include "exception.h"
#include "hv.h"
#include "hv_pmu.h"
#include "smp.h"
#include "utils.h"

/* GIC virtualization system registers */
#define SYS_ICH_AP0R0_EL2 sys_reg(3, 4, 12, 8, 0)
#define SYS_ICH_AP1R0_EL2 sys_reg(3, 4, 12, 9, 0)
#define SYS_ICH_HCR_EL2   sys_reg(3, 4, 12, 11, 0)
#define SYS_ICH_VTR_EL2   sys_reg(3, 4, 12, 11, 1)
#define SYS_ICH_MISR_EL2  sys_reg(3, 4, 12, 11, 2)
#define SYS_ICH_ELRSR_EL2 sys_reg(3, 4, 12, 11, 5)
#define SYS_ICH_VMCR_EL2  sys_reg(3, 4, 12, 11, 7)

#define ICH_HCR_EN  BIT(0)
#define ICH_HCR_UIE BIT(1)

#define ICH_LR_VINTID   GENMASK(31, 0)
#define ICH_LR_EOI      BIT(41)
#define ICH_LR_PRIORITY GENMASK(55, 48)
#define ICH_LR_GROUP    BIT(60)
#define ICH_LR_HW       BIT(61)
#define ICH_LR_STATE    GENMASK(63, 62)
#define LR_STATE_PEND   1
#define LR_STATE_ACT    2

/* Guest-side GIC CPU interface registers that trap to EL2 */
#define SYS_ICC_SGI1R_EL1  sys_reg(3, 0, 12, 11, 5)
#define SYS_ICC_ASGI1R_EL1 sys_reg(3, 0, 12, 11, 6)
#define SYS_ICC_SGI0R_EL1  sys_reg(3, 0, 12, 11, 7)

/* ID registers (HCR_EL2.TID3) */
#define SYS_ID_AA64PFR0_EL1  sys_reg(3, 0, 0, 4, 0)
#define SYS_ID_AA64PFR1_EL1  sys_reg(3, 0, 0, 4, 1)
#define SYS_ID_AA64PFR2_EL1  sys_reg(3, 0, 0, 4, 2)
#define SYS_ID_AA64ZFR0_EL1  sys_reg(3, 0, 0, 4, 4)
#define SYS_ID_AA64SMFR0_EL1 sys_reg(3, 0, 0, 4, 5)
#define SYS_ID_AA64DFR0_EL1  sys_reg(3, 0, 0, 5, 0)
#define SYS_ID_AA64DFR1_EL1  sys_reg(3, 0, 0, 5, 1)
#define SYS_ID_AA64AFR0_EL1  sys_reg(3, 0, 0, 5, 4)
#define SYS_ID_AA64AFR1_EL1  sys_reg(3, 0, 0, 5, 5)
#define SYS_ID_AA64ISAR0_EL1 sys_reg(3, 0, 0, 6, 0)
#define SYS_ID_AA64ISAR1_EL1 sys_reg(3, 0, 0, 6, 1)
#define SYS_ID_AA64ISAR2_EL1 sys_reg(3, 0, 0, 6, 2)
#define SYS_ID_AA64MMFR0_EL1 sys_reg(3, 0, 0, 7, 0)
#define SYS_ID_AA64MMFR1_EL1 sys_reg(3, 0, 0, 7, 1)
#define SYS_ID_AA64MMFR2_EL1 sys_reg(3, 0, 0, 7, 2)
#define SYS_ID_AA64MMFR3_EL1 sys_reg(3, 0, 0, 7, 3)
#define SYS_ID_AA64MMFR4_EL1 sys_reg(3, 0, 0, 7, 4)

#define PFR0_GIC GENMASK(27, 24)
#define PFR1_MTE GENMASK(11, 8)

/* Distributor (GICD) */
#define GICD_CTLR       0x0000
#define GICD_TYPER      0x0004
#define GICD_IIDR       0x0008
#define GICD_TYPER2     0x000c
#define GICD_STATUSR    0x0010
#define GICD_IGROUPR    0x0080
#define GICD_ISENABLER  0x0100
#define GICD_ICENABLER  0x0180
#define GICD_ISPENDR    0x0200
#define GICD_ICPENDR    0x0280
#define GICD_ISACTIVER  0x0300
#define GICD_ICACTIVER  0x0380
#define GICD_IPRIORITYR 0x0400
#define GICD_ITARGETSR  0x0800
#define GICD_ICFGR      0x0c00
#define GICD_IGRPMODR   0x0d00
#define GICD_IROUTER    0x6000
#define GICD_PIDR2      0xffe8

#define GICD_CTLR_ENABLE_G1A BIT(1)
#define GICD_CTLR_ARE_NS     BIT(4)
#define GICD_CTLR_DS         BIT(6)

#define GICD_SIZE 0x10000

/* Redistributor (GICR): RD_base + SGI_base, 64K each */
#define GICR_CTLR    0x0000
#define GICR_IIDR    0x0004
#define GICR_TYPER   0x0008
#define GICR_STATUSR 0x0010
#define GICR_WAKER   0x0014
#define GICR_PIDR2   0xffe8
#define GICR_SGI     0x10000
#define GICR_STRIDE  0x20000

#define GICR_WAKER_PS BIT(1)
#define GICR_WAKER_CA BIT(2)

#define GIC_IIDR           0x0000043b // implementer ARM-compatible encoding, product 0
#define GIC_PIDR2_ARCHREV3 0x3b

#define NR_IDS    1024 // INTIDs 0..1023
#define FIRST_SPI 32
#define LAST_SPI  1019
#define NR_WORDS  (NR_IDS / 64)

#define AIC2_CONFIG        0x0014
#define AIC2_CONFIG_ENABLE BIT(0)

#define PPI_PTIMER 30
#define PPI_VTIMER 27

struct virq {
    u8 prio;
    bool enabled;
    bool pending;
    bool pend_req; // set by a source while the IRQ may be in an LR on another CPU
    bool active;
    bool edge;
    bool hw;   // backed by an AIC source
    bool sw_source, sw_level; // persistent line from an emulated peripheral
    u8 target; // CPU index (SPIs)
    u8 aic_die;
    u16 aic_num;
    u64 route; // GICD_IROUTER
};

struct vgic_cpu {
    struct virq priv[FIRST_SPI];
    u64 cand[NR_WORDS]; // deliverable: (pending && enabled) || active
    u32 lr_intid[16];
    u32 lr_used; // bitmask of LRs we filled
    u32 waker;
    bool vtimer_level, ptimer_level;
};

bool hv_vgic_enabled = false;
static bool vgic_trap_id;

static u64 gicd_base, gicr_base;
static u32 gicd_ctlr;
static int nr_vcpus;
static int vcpu_cpu[MAX_CPUS]; // redistributor index -> CPU index
static int nr_lr;

static struct virq vgic_spi[NR_IDS];
static struct vgic_cpu vgic_cpus[MAX_CPUS];
static u16 aic_to_intid[AIC_MAX_DIES][AIC_MAX_HW_NUM];

static DECLARE_SPINLOCK(vgic_lock);

static u32 unmapped_reports;
static u32 irq_reports;

/* ---- helpers ---- */

static bool cpu_valid(int cpu)
{
    return cpu >= 0 && cpu < MAX_CPUS && (cpu == boot_cpu_idx || smp_is_alive(cpu));
}

static struct virq *vgic_irq(int cpu, u32 intid)
{
    if (intid < FIRST_SPI)
        return &vgic_cpus[cpu].priv[intid];
    if (intid <= LAST_SPI)
        return &vgic_spi[intid];
    return NULL;
}

static int irq_target(u32 intid, int cpu, struct virq *irq)
{
    return intid < FIRST_SPI ? cpu : irq->target;
}

static void aic_hw_mask(struct virq *irq, bool mask)
{
    u32 num = irq->aic_num, die = irq->aic_die;

    if (mask)
        write32(aic->base + aic->regs.mask_set + die * aic->intmaskset_stride + 4 * (num / 32),
                BIT(num & 31));
    else
        write32(aic->base + aic->regs.mask_clr + die * aic->intmaskclear_stride + 4 * (num / 32),
                BIT(num & 31));
}

static void kick(int cpu)
{
    if (cpu != smp_id())
        smp_send_ipi(cpu);
}

/*
 * Recompute an IRQ's membership in its target's candidate set, and the AIC mask for hardware
 * IRQs (unmasked only while enabled, not pending and not active). Returns the target CPU if it
 * should be kicked, else -1.
 */
static int vgic_update(int cpu, u32 intid, struct virq *irq)
{
    int tgt = irq_target(intid, cpu, irq);
    u64 *word = &vgic_cpus[tgt].cand[intid / 64];
    bool cand = (irq->pending && irq->enabled) || irq->active;
    bool was = *word & BIT(intid % 64);

    if (cand)
        *word |= BIT(intid % 64);
    else
        *word &= ~BIT(intid % 64);

    if (irq->hw)
        aic_hw_mask(irq, !irq->enabled || irq->pending || irq->active);

    return (cand && !was) ? tgt : -1;
}

static void vgic_retarget(u32 intid, struct virq *irq, int new_tgt)
{
    if (new_tgt == irq->target)
        return;
    vgic_cpus[irq->target].cand[intid / 64] &= ~BIT(intid % 64);
    irq->target = new_tgt;
    int k = vgic_update(0, intid, irq);
    if (k >= 0)
        kick(k);
}

static int route_to_cpu(u64 route)
{
    if (route & BIT(31)) // IRM: any participating CPU
        return boot_cpu_idx;

    u64 aff = (route & 0xffffff) | ((route >> 32 & 0xff) << 32);
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!cpu_valid(i))
            continue;
        u64 mpidr = smp_get_mpidr(i);
        if (((mpidr & 0xffffff) | (mpidr & 0xff00000000UL)) == aff)
            return i;
    }
    return boot_cpu_idx;
}

/* Raise an interrupt (edge semantics for SGIs, a fresh assertion for level sources) */
static void vgic_raise(int cpu, u32 intid)
{
    struct virq *irq = vgic_irq(cpu, intid);
    if (!irq)
        return;
    irq->pending = true;
    irq->pend_req = true;
    int k = vgic_update(cpu, intid, irq);
    if (k >= 0)
        kick(k);
}

/* ---- list registers ---- */

static u64 lr_read(int n)
{
    switch (n) {
        case 0:
            return mrs(sys_reg(3, 4, 12, 12, 0));
        case 1:
            return mrs(sys_reg(3, 4, 12, 12, 1));
        case 2:
            return mrs(sys_reg(3, 4, 12, 12, 2));
        case 3:
            return mrs(sys_reg(3, 4, 12, 12, 3));
        case 4:
            return mrs(sys_reg(3, 4, 12, 12, 4));
        case 5:
            return mrs(sys_reg(3, 4, 12, 12, 5));
        case 6:
            return mrs(sys_reg(3, 4, 12, 12, 6));
        case 7:
            return mrs(sys_reg(3, 4, 12, 12, 7));
        case 8:
            return mrs(sys_reg(3, 4, 12, 13, 0));
        case 9:
            return mrs(sys_reg(3, 4, 12, 13, 1));
        case 10:
            return mrs(sys_reg(3, 4, 12, 13, 2));
        case 11:
            return mrs(sys_reg(3, 4, 12, 13, 3));
        case 12:
            return mrs(sys_reg(3, 4, 12, 13, 4));
        case 13:
            return mrs(sys_reg(3, 4, 12, 13, 5));
        case 14:
            return mrs(sys_reg(3, 4, 12, 13, 6));
        case 15:
            return mrs(sys_reg(3, 4, 12, 13, 7));
    }
    return 0;
}

static void lr_write(int n, u64 v)
{
    switch (n) {
        case 0:
            msr(sys_reg(3, 4, 12, 12, 0), v);
            break;
        case 1:
            msr(sys_reg(3, 4, 12, 12, 1), v);
            break;
        case 2:
            msr(sys_reg(3, 4, 12, 12, 2), v);
            break;
        case 3:
            msr(sys_reg(3, 4, 12, 12, 3), v);
            break;
        case 4:
            msr(sys_reg(3, 4, 12, 12, 4), v);
            break;
        case 5:
            msr(sys_reg(3, 4, 12, 12, 5), v);
            break;
        case 6:
            msr(sys_reg(3, 4, 12, 12, 6), v);
            break;
        case 7:
            msr(sys_reg(3, 4, 12, 12, 7), v);
            break;
        case 8:
            msr(sys_reg(3, 4, 12, 13, 0), v);
            break;
        case 9:
            msr(sys_reg(3, 4, 12, 13, 1), v);
            break;
        case 10:
            msr(sys_reg(3, 4, 12, 13, 2), v);
            break;
        case 11:
            msr(sys_reg(3, 4, 12, 13, 3), v);
            break;
        case 12:
            msr(sys_reg(3, 4, 12, 13, 4), v);
            break;
        case 13:
            msr(sys_reg(3, 4, 12, 13, 5), v);
            break;
        case 14:
            msr(sys_reg(3, 4, 12, 13, 6), v);
            break;
        case 15:
            msr(sys_reg(3, 4, 12, 13, 7), v);
            break;
    }
}

/* Guest timer line level: enabled, condition met, not masked */
static bool timer_level(u64 ctl)
{
    return (ctl & (CNTx_CTL_ENABLE | CNTx_CTL_IMASK | CNTx_CTL_ISTATUS)) ==
           (CNTx_CTL_ENABLE | CNTx_CTL_ISTATUS);
}

static void vgic_sync_timer(int cpu, u32 intid, bool level, u64 ena_bit)
{
    struct virq *irq = &vgic_cpus[cpu].priv[intid];

    // Level: pending follows the line, but not while the guest is still handling it (the EOI
    // maintenance interrupt brings us back to resample after deactivation).
    if (!irq->pend_req)
        irq->pending = level && !irq->active;
    vgic_update(cpu, intid, irq);

    // Keep the VM-timer FIQ off while the line is asserted (the guest sees it through the LR,
    // and the EOI maintenance interrupt brings us back to re-check), on otherwise.
    if (level)
        reg_clr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, ena_bit);
    else
        reg_set(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, ena_bit);
}

/* Called on this CPU right before returning to the guest. */
void hv_vgic_flush(void)
{
    int cpu = smp_id();
    struct vgic_cpu *vc = &vgic_cpus[cpu];

    spin_lock(&vgic_lock);

    /* 1. Fold the list registers back into the IRQ state */
    for (int n = 0; n < nr_lr; n++) {
        if (!(vc->lr_used & BIT(n)))
            continue;
        u32 intid = vc->lr_intid[n];
        u64 lr = lr_read(n);
        lr_write(n, 0);

        struct virq *irq = vgic_irq(cpu, intid);
        if (!irq)
            continue;
        u32 state = FIELD_GET(ICH_LR_STATE, lr);
        bool was_active = irq->active;
        irq->active = state & LR_STATE_ACT;
        /*
         * A software level line that the guest just deactivated while it is still high is
         * re-pended from the next HV tick (hv_vgic_retrigger), not on this exit: Windows'
         * stornvme ISR leaves INTx asserted for its DPC, and an immediate re-delivery took the
         * interrupt again before the DPC could run (livelock, then DPC watchdog 0x133).
         */
        if (irq->sw_source)
            irq->pending = irq->sw_level && !irq->active &&
                           !(was_active && !(state & LR_STATE_PEND) && !irq->pend_req);
        else
            irq->pending = (state & LR_STATE_PEND) || irq->pend_req;
        irq->pend_req = false;
        vgic_update(cpu, intid, irq);
    }
    vc->lr_used = 0;

    /* 2. Timers (level, sampled now) */
    bool vlevel = timer_level(mrs(CNTV_CTL_EL02));
    bool plevel = timer_level(mrs(CNTP_CTL_EL02));
    vgic_sync_timer(cpu, PPI_VTIMER, vlevel, VM_TMR_FIQ_ENA_ENA_V);
    vgic_sync_timer(cpu, PPI_PTIMER, plevel, VM_TMR_FIQ_ENA_ENA_P);

    /* 3. Refill with the highest-priority candidates (lower value = higher priority) */
    u32 pick[16];
    u8 pick_prio[16];
    int npick = 0;
    bool overflow = false;

    for (int w = 0; w < NR_WORDS; w++) {
        u64 bits = vc->cand[w];
        while (bits) {
            int b = __builtin_ctzl(bits);
            bits &= bits - 1;
            u32 intid = w * 64 + b;
            struct virq *irq = vgic_irq(cpu, intid);
            if (!irq)
                continue;
            if (!gicd_ctlr && intid >= FIRST_SPI && !irq->active)
                continue; // distributor disabled
            if (npick < nr_lr) {
                pick[npick] = intid;
                pick_prio[npick] = irq->prio;
                npick++;
                continue;
            }
            overflow = true;
            int worst = 0;
            for (int i = 1; i < npick; i++)
                if (pick_prio[i] > pick_prio[worst])
                    worst = i;
            if (irq->prio < pick_prio[worst]) {
                pick[worst] = intid;
                pick_prio[worst] = irq->prio;
            }
        }
    }

    for (int n = 0; n < npick; n++) {
        u32 intid = pick[n];
        struct virq *irq = vgic_irq(cpu, intid);
        u64 state = (irq->pending ? LR_STATE_PEND : 0) | (irq->active ? LR_STATE_ACT : 0);
        u64 lr = FIELD_PREP(ICH_LR_VINTID, intid) | FIELD_PREP(ICH_LR_PRIORITY, irq->prio) |
                 ICH_LR_GROUP | FIELD_PREP(ICH_LR_STATE, state);
        // Level sources need to know when the guest is done with them
        if (irq->hw || irq->sw_source || intid == PPI_VTIMER || intid == PPI_PTIMER)
            lr |= ICH_LR_EOI;
        lr_write(n, lr);
        vc->lr_intid[n] = intid;
        vc->lr_used |= BIT(n);
        irq->pend_req = false; // the pending state now lives in the LR
    }

    msr(SYS_ICH_HCR_EL2, ICH_HCR_EN | (overflow ? ICH_HCR_UIE : 0));
    sysop("isb");

    spin_unlock(&vgic_lock);
}

bool hv_psci_vcpu_pending(int cpu)
{
    if (!hv_vgic_enabled)
        return false;
    struct vgic_cpu *vc = &vgic_cpus[cpu];
    for (int w = 0; w < NR_WORDS; w++)
        if (vc->cand[w])
            return true;
    // A guest timer that fired while its FIQ was disabled
    return timer_level(mrs(CNTV_CTL_EL02)) || timer_level(mrs(CNTP_CTL_EL02));
}

/* ---- physical IRQs (HCR_EL2.IMO) ---- */

void hv_vgic_handle_irq(void)
{
    u32 ev;

    while ((ev = aic_ack())) {
        u32 type = FIELD_GET(AIC_EVENT_TYPE, ev);
        u32 die = FIELD_GET(AIC_EVENT_DIE, ev);
        u32 num = FIELD_GET(AIC_EVENT_NUM, ev);

        if (type != AIC_EVENT_TYPE_HW) {
            if (unmapped_reports < 16) {
                printf("vGIC: unexpected AIC event 0x%x\n", ev);
                unmapped_reports++;
            }
            continue;
        }

        if (hv_amcc_handle_irq(die * aic->max_irq + num)) {
            write32(aic->base + aic->regs.mask_clr + die * aic->intmaskclear_stride +
                        4 * (num / 32),
                    BIT(num & 31));
            continue;
        }

        u32 intid = (die < AIC_MAX_DIES && num < AIC_MAX_HW_NUM) ? aic_to_intid[die][num] : 0;
        if (!intid) {
            // Stays masked (AIC masks on ack)
            if (unmapped_reports < 16) {
                printf("vGIC: unmapped AIC IRQ die %u num %u, left masked\n", die, num);
                unmapped_reports++;
            }
            continue;
        }

        if (irq_reports < 8) {
            printf("vGIC: AIC IRQ %u:%u -> INTID %u on CPU %d\n", die, num, intid, smp_id());
            irq_reports++;
        }

        spin_lock(&vgic_lock);
        vgic_raise(smp_id(), intid);
        spin_unlock(&vgic_lock);
    }
}

/* ---- trapped system registers ---- */

static void vgic_sgi(u64 val, bool group0)
{
    UNUSED(group0);
    u32 intid = FIELD_GET(GENMASK(27, 24), val);
    bool irm = val & BIT(40);
    u16 list = val & 0xffff;
    u64 aff1 = FIELD_GET(GENMASK(23, 16), val);
    u64 aff2 = FIELD_GET(GENMASK(39, 32), val);
    u64 aff3 = FIELD_GET(GENMASK(55, 48), val);
    u32 rs = FIELD_GET(GENMASK(47, 44), val);
    int self = smp_id();

    spin_lock(&vgic_lock);
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!cpu_valid(i))
            continue;
        u64 mpidr = smp_get_mpidr(i);
        if (irm) {
            if (i == self)
                continue;
        } else {
            if (FIELD_GET(GENMASK(15, 8), mpidr) != aff1 ||
                FIELD_GET(GENMASK(23, 16), mpidr) != aff2 ||
                FIELD_GET(GENMASK(39, 32), mpidr) != aff3)
                continue;
            u32 aff0 = mpidr & 0xff;
            if (aff0 / 16 != rs || !(list & BIT(aff0 % 16)))
                continue;
        }
        vgic_raise(i, intid);
    }
    spin_unlock(&vgic_lock);
}

#define ID_PASS(r)                                                                                 \
    case SYSREG_ISS(r):                                                                            \
        val = _mrs(sr_tkn(r));                                                                     \
        break;

static bool vgic_read_id(u64 reg, u64 *out)
{
    u64 val;

    switch (reg) {
        ID_PASS(SYS_ID_AA64PFR0_EL1)
        ID_PASS(SYS_ID_AA64PFR1_EL1)
        ID_PASS(SYS_ID_AA64PFR2_EL1)
        ID_PASS(SYS_ID_AA64ZFR0_EL1)
        ID_PASS(SYS_ID_AA64SMFR0_EL1)
        ID_PASS(SYS_ID_AA64DFR0_EL1)
        ID_PASS(SYS_ID_AA64DFR1_EL1)
        ID_PASS(SYS_ID_AA64AFR0_EL1)
        ID_PASS(SYS_ID_AA64AFR1_EL1)
        ID_PASS(SYS_ID_AA64ISAR0_EL1)
        ID_PASS(SYS_ID_AA64ISAR1_EL1)
        ID_PASS(SYS_ID_AA64ISAR2_EL1)
        ID_PASS(SYS_ID_AA64MMFR0_EL1)
        ID_PASS(SYS_ID_AA64MMFR1_EL1)
        ID_PASS(SYS_ID_AA64MMFR2_EL1)
        ID_PASS(SYS_ID_AA64MMFR3_EL1)
        ID_PASS(SYS_ID_AA64MMFR4_EL1)
        default:
            // Rest of the ID space (op0=3 op1=0 CRn=0 CRm=1..7): AArch32 / reserved, RAZ
            if (FIELD_GET(ESR_ISS_MSR_OP0, reg) == 3 && FIELD_GET(ESR_ISS_MSR_OP1, reg) == 0 &&
                FIELD_GET(ESR_ISS_MSR_CRn, reg) == 0 && FIELD_GET(ESR_ISS_MSR_CRm, reg) >= 1 &&
                FIELD_GET(ESR_ISS_MSR_CRm, reg) <= 7) {
                val = 0;
                break;
            }
            return false;
    }

    if (reg == SYSREG_ISS(SYS_ID_AA64PFR0_EL1)) {
        val &= ~PFR0_GIC;
        val |= FIELD_PREP(PFR0_GIC, 1); // GICv3 system register interface
    } else if (reg == SYSREG_ISS(SYS_ID_AA64PFR1_EL1)) {
        val &= ~PFR1_MTE; // no MTE for the guest
    } else if (reg == SYSREG_ISS(SYS_ID_AA64DFR0_EL1)) {
        val = hv_pmu_guest_dfr0(val);
    }

    *out = val;
    return true;
}

bool hv_vgic_handle_msr(struct exc_info *ctx, u64 reg, u64 rt, bool is_read)
{
    if (!hv_vgic_enabled)
        return false;

    u64 *regs = ctx->regs;

    switch (reg) {
        case SYSREG_ISS(SYS_ICC_SGI1R_EL1):
        case SYSREG_ISS(SYS_ICC_ASGI1R_EL1):
            if (is_read)
                return false;
            vgic_sgi(regs[rt], false);
            return true;
        case SYSREG_ISS(SYS_ICC_SGI0R_EL1):
            if (is_read)
                return false;
            vgic_sgi(regs[rt], true);
            return true;
    }

    if (vgic_trap_id && is_read) {
        u64 val;
        if (vgic_read_id(reg, &val)) {
            regs[rt] = val;
            return true;
        }
    }

    return false;
}

/* ---- MMIO: common bit-array registers ---- */

enum bitreg { BR_ENABLE, BR_PEND, BR_ACTIVE };

static u32 bits_read(int cpu, u32 first, enum bitreg which)
{
    u32 v = 0;
    for (int i = 0; i < 32; i++) {
        struct virq *irq = vgic_irq(cpu, first + i);
        if (!irq)
            continue;
        bool b = which == BR_ENABLE ? irq->enabled : which == BR_PEND ? irq->pending : irq->active;
        if (b)
            v |= BIT(i);
    }
    return v;
}

static void bits_write(int cpu, u32 first, enum bitreg which, bool set, u32 val)
{
    for (int i = 0; i < 32; i++) {
        if (!(val & BIT(i)))
            continue;
        u32 intid = first + i;
        struct virq *irq = vgic_irq(cpu, intid);
        if (!irq)
            continue;
        switch (which) {
            case BR_ENABLE:
                irq->enabled = set;
                break;
            case BR_PEND:
                irq->pending = set;
                irq->pend_req = set;
                break;
            case BR_ACTIVE:
                irq->active = set;
                break;
        }
        int k = vgic_update(cpu, intid, irq);
        if (k >= 0)
            kick(k);
    }
}

/* Accesses to the 0x080..0xd7f range shared by GICD (SPIs) and GICR SGI_base (SGIs/PPIs) */
static bool irq_regs_access(int cpu, u64 off, u64 *val, bool write, int width, bool spi_only)
{
    u32 bytes = 1 << width;

    if (off >= GICD_IPRIORITYR && off < GICD_IPRIORITYR + NR_IDS) {
        for (u32 i = 0; i < bytes; i++) {
            u32 intid = off - GICD_IPRIORITYR + i;
            struct virq *irq = (spi_only && intid < FIRST_SPI) || (!spi_only && intid >= FIRST_SPI)
                                   ? NULL
                                   : vgic_irq(cpu, intid);
            if (write) {
                if (irq)
                    irq->prio = (*val >> (8 * i)) & 0xf8; // 5 priority bits
            } else {
                if (i == 0)
                    *val = 0;
                if (irq)
                    *val |= (u64)irq->prio << (8 * i);
            }
        }
        return true;
    }

    if (width != 2) {
        if (!write)
            *val = 0;
        return true;
    }

    u32 n = (off & 0x7f) / 4; // register index within the block
    u32 first = n * 32;
    bool valid = spi_only ? (n >= 1 && first <= LAST_SPI) : (n == 0);

    u64 base = off & ~0x7fUL;
    switch (base) {
        case GICD_IGROUPR:
            if (!write)
                *val = valid ? 0xffffffff : 0; // all Group 1 (non-secure)
            return true;
        case GICD_ISENABLER:
        case GICD_ICENABLER:
        case GICD_ISPENDR:
        case GICD_ICPENDR:
        case GICD_ISACTIVER:
        case GICD_ICACTIVER: {
            enum bitreg which = (base <= GICD_ICENABLER) ? BR_ENABLE
                                : (base <= GICD_ICPENDR) ? BR_PEND
                                                         : BR_ACTIVE;
            bool set = !(base & 0x80);
            if (!valid) {
                if (!write)
                    *val = 0;
                return true;
            }
            if (write)
                bits_write(cpu, first, which, set, *val);
            else
                *val = bits_read(cpu, first, which);
            return true;
        }
    }

    if (off >= GICD_ICFGR && off < GICD_ICFGR + NR_IDS / 4) {
        u32 idx = (off - GICD_ICFGR) / 4; // 16 IRQs per register
        u32 first16 = idx * 16;
        bool ok = spi_only ? first16 >= FIRST_SPI : first16 < FIRST_SPI;
        if (!write)
            *val = 0;
        if (!ok)
            return true;
        for (int i = 0; i < 16; i++) {
            u32 intid = first16 + i;
            struct virq *irq = vgic_irq(cpu, intid);
            if (!irq)
                continue;
            if (write) {
                if (intid >= 16) // SGIs are always edge
                    irq->edge = (*val >> (2 * i + 1)) & 1;
            } else if (irq->edge) {
                *val |= 2UL << (2 * i);
            }
        }
        return true;
    }

    // IGRPMODR, NSACR, ITARGETSR (ARE=1): RAZ/WI
    if (!write)
        *val = 0;
    return true;
}

/* ---- GICD ---- */

static bool vgic_gicd_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - gicd_base;
    int cpu = smp_id();

    spin_lock(&vgic_lock);

    if (off >= GICD_IROUTER + 8 * FIRST_SPI && off < GICD_IROUTER + 8 * (LAST_SPI + 1)) {
        u32 intid = (off - GICD_IROUTER) / 8;
        struct virq *irq = &vgic_spi[intid];
        u32 shift = (off & 4) * 8;
        u64 mask = width == 3 ? ~0UL : (0xffffffffUL << shift);
        if (write) {
            u64 v = width == 3 ? *val : (*val << shift);
            // Valid fields: Aff3 [39:32], IRM [31], Aff2..Aff0 [23:0]
            irq->route = ((irq->route & ~mask) | (v & mask)) & 0xff80ffffffUL;
            vgic_retarget(intid, irq, route_to_cpu(irq->route));
        } else {
            *val = width == 3 ? irq->route : (irq->route >> shift) & 0xffffffff;
        }
        goto out;
    }

    if (off >= GICD_IGROUPR && off < GICD_IGRPMODR + 0x80) {
        irq_regs_access(cpu, off, val, write, width, true);
        goto out;
    }

    if (write) {
        if (off == GICD_CTLR) {
            gicd_ctlr = *val & GICD_CTLR_ENABLE_G1A;
            // newly enabled SPIs may need delivery
            for (int i = 0; i < MAX_CPUS; i++)
                if (cpu_valid(i))
                    kick(i);
        }
        goto out;
    }

    switch (off) {
        case GICD_CTLR:
            *val = gicd_ctlr | GICD_CTLR_ARE_NS | GICD_CTLR_DS;
            break;
        case GICD_TYPER:
            // ITLinesNumber = 31 (1024 IDs), IDbits = 15 (16-bit), no LPIs/MBIS, no security
            *val = (NR_IDS / 32 - 1) | (15 << 19) | ((u32)min(nr_vcpus - 1, 7) << 5);
            break;
        case GICD_IIDR:
            *val = GIC_IIDR;
            break;
        case GICD_PIDR2:
            *val = GIC_PIDR2_ARCHREV3;
            break;
        default:
            *val = 0;
            break;
    }

out:
    spin_unlock(&vgic_lock);
    return true;
}

/* ---- GICR ---- */

static bool vgic_gicr_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - gicr_base;
    int idx = off / GICR_STRIDE;
    off %= GICR_STRIDE;

    if (idx >= nr_vcpus) {
        if (!write)
            *val = 0;
        return true;
    }
    int cpu = vcpu_cpu[idx];
    struct vgic_cpu *vc = &vgic_cpus[cpu];

    spin_lock(&vgic_lock);

    if (off >= GICR_SGI) {
        irq_regs_access(cpu, off - GICR_SGI, val, write, width, false);
        goto out;
    }

    if (write) {
        if (off == GICR_WAKER) {
            vc->waker = *val & GICR_WAKER_PS;
            if (vc->waker)
                vc->waker |= GICR_WAKER_CA;
        }
        goto out;
    }

    u64 mpidr = smp_get_mpidr(cpu);
    u64 aff = (mpidr & 0xffffff) | ((mpidr >> 32 & 0xff) << 24);
    u64 typer = (aff << 32) | ((u64)idx << 8) | (idx == nr_vcpus - 1 ? BIT(4) : 0);

    switch (off) {
        case GICR_CTLR:
        case GICR_STATUSR:
            *val = 0;
            break;
        case GICR_IIDR:
            *val = GIC_IIDR;
            break;
        case GICR_TYPER:
            *val = width == 3 ? typer : (typer & 0xffffffff);
            break;
        case GICR_TYPER + 4:
            *val = typer >> 32;
            break;
        case GICR_WAKER:
            *val = vc->waker;
            break;
        case GICR_PIDR2:
            *val = GIC_PIDR2_ARCHREV3;
            break;
        default:
            *val = 0;
            break;
    }

out:
    spin_unlock(&vgic_lock);
    return true;
}

/* ---- setup ---- */

/* Per-CPU part, on each CPU before it first enters the guest */
void hv_vgic_cpu_init(void)
{
    if (!hv_vgic_enabled)
        return;

    int cpu = smp_id();
    for (int n = 0; n < nr_lr; n++)
        lr_write(n, 0);
    memset(vgic_cpus[cpu].lr_intid, 0, sizeof(vgic_cpus[cpu].lr_intid));
    msr(SYS_ICH_AP0R0_EL2, 0);
    msr(SYS_ICH_AP1R0_EL2, 0);
    msr(SYS_ICH_VMCR_EL2, 0);
    msr(SYS_ICH_HCR_EL2, ICH_HCR_EN);
    sysop("isb");
}

int hv_vgic_init(u64 gicd, u64 gicr, u64 flags)
{
    if (!aic) {
        printf("vGIC: no AIC\n");
        return -1;
    }

    nr_lr = (mrs(SYS_ICH_VTR_EL2) & 0x1f) + 1;
    if (nr_lr > 16)
        nr_lr = 16;

    gicd_base = gicd;
    gicr_base = gicr;
    gicd_ctlr = 0;
    vgic_trap_id = flags & 1;
    unmapped_reports = 0;
    irq_reports = 0;

    memset(vgic_spi, 0, sizeof(vgic_spi));
    memset(vgic_cpus, 0, sizeof(vgic_cpus));
    memset(aic_to_intid, 0, sizeof(aic_to_intid));

    nr_vcpus = 0;
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!cpu_valid(i))
            continue;
        vcpu_cpu[nr_vcpus++] = i;
        for (int j = 0; j < FIRST_SPI; j++) {
            vgic_cpus[i].priv[j].edge = j < 16;
            vgic_cpus[i].priv[j].enabled = j < 16; // SGIs: enabled out of reset on many impls
        }
        vgic_cpus[i].waker = GICR_WAKER_PS | GICR_WAKER_CA;
    }
    for (int i = FIRST_SPI; i <= LAST_SPI; i++) {
        vgic_spi[i].target = boot_cpu_idx;
        vgic_spi[i].route = smp_get_mpidr(boot_cpu_idx) & 0xff00ffffffUL;
    }

    /*
     * Take over the AIC like an OS would: mask every line and clear software triggers, then
     * set the global enable (AIC2+ CONFIG.ENABLE). Nothing else enables it when m1n1 does not
     * hand the AIC to Linux; without it no hardware IRQ is delivered to any CPU.
     */
    for (u32 die = 0; die < aic->nr_die; die++) {
        for (u32 i = 0; i < (aic->nr_irq + 31) / 32; i++) {
            write32(aic->base + aic->regs.mask_set + die * aic->intmaskset_stride + 4 * i,
                    0xffffffff);
            write32(aic->base + aic->regs.sw_clr + die * aic->intmaskclear_stride + 4 * i,
                    0xffffffff);
        }
    }
    if (aic->version >= 2)
        set32(aic->base + AIC2_CONFIG, AIC2_CONFIG_ENABLE);

    if (hv_map_hook(gicd_base, vgic_gicd_hook, GICD_SIZE) < 0 ||
        hv_map_hook(gicr_base, vgic_gicr_hook, GICR_STRIDE * nr_vcpus) < 0) {
        printf("vGIC: failed to map MMIO hooks\n");
        return -1;
    }

    hv_vgic_enabled = true;
    printf("vGIC: GICv3 GICD @ 0x%lx, GICR @ 0x%lx (%d CPUs), %d LRs%s\n", gicd_base, gicr_base,
           nr_vcpus, nr_lr, vgic_trap_id ? ", ID regs trapped" : "");
    return 0;
}

int hv_vgic_map_irq(u32 intid, u32 die, u32 num)
{
    if (intid < FIRST_SPI || intid > LAST_SPI || die >= AIC_MAX_DIES || num >= AIC_MAX_HW_NUM)
        return -1;

    spin_lock(&vgic_lock);
    struct virq *irq = &vgic_spi[intid];
    irq->hw = true;
    irq->aic_die = die;
    irq->aic_num = num;
    aic_to_intid[die][num] = intid;
    aic_hw_mask(irq, true); // unmasked once the guest enables it
    spin_unlock(&vgic_lock);
    return 0;
}

bool hv_vgic_trap_id(void)
{
    return vgic_trap_id;
}

/* Testing aid: raise a virtual interrupt from the host */
int hv_vgic_inject(u32 cpu, u32 intid)
{
    if (!hv_vgic_enabled || !cpu_valid(cpu))
        return -1;
    spin_lock(&vgic_lock);
    vgic_raise(cpu, intid);
    spin_unlock(&vgic_lock);
    return 0;
}

/* INTx and other emulated level sources. Re-sample after guest EOI; retract a pending LR on
 * deassertion. Unlike inject(), repeated assertions must not create extra pending edges. */
/* HV tick: re-pend software level lines that are still high and idle (see the fold above). */
void hv_vgic_retrigger(u32 intid)
{
    if (!hv_vgic_enabled || intid < FIRST_SPI || intid > LAST_SPI)
        return;
    spin_lock(&vgic_lock);
    struct virq *irq = &vgic_spi[intid];
    if (irq->sw_source && irq->sw_level && !irq->pending && !irq->active) {
        irq->pending = true;
        vgic_update(0, intid, irq);
        kick(irq->target);
    }
    spin_unlock(&vgic_lock);
}

int hv_vgic_set_irq(u32 intid, bool level)
{
    if (!hv_vgic_enabled || intid < FIRST_SPI || intid > LAST_SPI)
        return -1;
    spin_lock(&vgic_lock);
    struct virq *irq = &vgic_spi[intid];
    if (irq->hw) {
        spin_unlock(&vgic_lock);
        return -1;
    }
    irq->sw_source = true;
    irq->sw_level = level;
    irq->pending = level && !irq->active;
    irq->pend_req = false;
    vgic_update(0, intid, irq);
    kick(irq->target); // also fold/retract a stale LR on a remote CPU
    spin_unlock(&vgic_lock);
    return 0;
}
