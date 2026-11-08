/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "hv.h"
#include "iodev.h"
#include "usb_dwc3.h"
#include "usb.h"
#include "adt.h"
#include "smp.h"
#include "string.h"
#include "uart.h"
#include "utils.h"

extern spinlock_t bhl;

#define WDT_TIMEOUT 3

static bool hv_wdt_active = false;
static bool hv_wdt_enabled = false;
static volatile u64 hv_wdt_timestamp = 0;
static u64 hv_wdt_timeout = 0;
/* A proxy round trip normally takes ms; a CPU stuck inside one (watchdog suspended) is a stall
 * too. hv_wdt_suspend() records when/who; 0 = not suspended. */
static volatile u64 hv_wdt_suspend_ts;
static volatile int hv_wdt_suspend_cpu = -1;
#define WDT_SUSPEND_TIMEOUT 20
static volatile u64 hv_wdt_breadcrumbs[MAX_CPUS] = {0};

static int hv_wdt_cpu;

static u64 cpu_dbg_base = 0;

void hv_do_panic(void)
{
    printf("Breadcrumbs:\n");
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu > 0 && !smp_is_alive(cpu))
            continue;

        u64 tmp = hv_wdt_breadcrumbs[cpu];

        printf("CPU %2d: ", cpu);
        for (int i = 56; i >= 0; i -= 8) {
            char c = (tmp >> i) & 0xff;
            if (c)
                printf("%c", c);
        }
        printf("\n");
    }

    printf("Attempting to enter proxy\n");
    iodev_console_flush();

    struct uartproxy_msg_start start = {
        .reason = START_HV,
        .code = HV_WDT_BARK,
    };

    uartproxy_run(&start);
}

/* Evidence for the host, readable from the bark proxy: lock owners before they were broken */
volatile s64 hv_wdt_bark_owners[2 + IODEV_NUM];
volatile s64 hv_wdt_bark_dwc3_owner;
u32 hv_wdt_usb_snap[48 * USB_IODEV_COUNT];
volatile u64 hv_wdt_bark_time;

void hv_wdt_bark(void)
{
    /* No physical UART output: on M5 a dead UART can spin forever in uart_putbyte. */
    hv_wdt_bark_time = mrs(CNTPCT_EL0);
    hv_wdt_bark_owners[0] = bhl.lock;
    iodev_force_unlock((s64 *)&hv_wdt_bark_owners[1]);
    hv_wdt_bark_dwc3_owner = usb_dwc3_force_unlock();
    /* Keep the SoC watchdog from resetting the machine while the host inspects it */
    if (hv_soc_wdt_cur)
        write32(hv_soc_wdt_cur, 0);
    /* The USB link itself may be what wedged (console writes could block): snapshot it and
     * re-enumerate first; then report and serve a fresh proxy here (host: attach a new
     * proxyclient, read hv_wdt_* / usb_dwc3_log). */
    usb_iodev_postmortem(hv_wdt_usb_snap);
    printf("HV watchdog: bark on CPU %d (bhl owner %ld, console owner %ld)\n", smp_id(),
           (long)hv_wdt_bark_owners[0], (long)hv_wdt_bark_owners[1]);
    printf("HV watchdog: dwc3 owner %ld, suspended by CPU %d %s, iodev owners",
           (long)hv_wdt_bark_dwc3_owner, hv_wdt_suspend_cpu,
           hv_wdt_suspend_ts ? "(stuck in proxy)" : "(not suspended)");
    for (int i = 2; i < 2 + IODEV_NUM; i++)
        printf(" %ld", (long)hv_wdt_bark_owners[i]);
    printf("\n");
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu > 0 && !smp_is_alive(cpu))
            continue;
        volatile struct hv_secondary_trace *t = &hv_secondary_trace[cpu];
        u64 tmp = hv_wdt_breadcrumbs[cpu];
        printf("CPU %2d: crumbs '", cpu);
        for (int i = 56; i >= 0; i -= 8) {
            char c = (tmp >> i) & 0xff;
            if (c)
                printf("%c", c);
        }
        printf("' pstage %ld cstage %ld elr 0x%lx esr 0x%lx lock %ld\n", (long)t->parent_stage,
               (long)t->cpu_stage, t->first_elr, t->first_esr, (long)t->lock_owner);
    }
    printf("HV watchdog: USB re-initialized for post-mortem on CPU %d\n", smp_id());
    uartproxy_run(NULL);
    reboot();
}

void hv_wdt_main(void)
{
    while (hv_wdt_active) {
        if (hv_wdt_enabled) {
            sysop("dmb ish");
            u64 timestamp = hv_wdt_timestamp;
            sysop("isb");
            u64 now = mrs(CNTPCT_EL0);
            sysop("isb");
            if ((now - timestamp) > hv_wdt_timeout)
                hv_wdt_bark();
        } else if (hv_wdt_suspend_ts) {
            u64 now = mrs(CNTPCT_EL0);
            if (now - hv_wdt_suspend_ts > mrs(CNTFRQ_EL0) * WDT_SUSPEND_TIMEOUT)
                hv_wdt_bark();
        }

        udelay(1000);

        sysop("dmb ish");
    }
}

void hv_wdt_pet(void)
{
    hv_wdt_timestamp = mrs(CNTPCT_EL0);
    sysop("dmb ish");
}

void hv_wdt_suspend(void)
{
    hv_wdt_suspend_cpu = smp_id();
    hv_wdt_suspend_ts = mrs(CNTPCT_EL0);
    hv_wdt_enabled = false;
    sysop("dsb ish");
}

void hv_wdt_resume(void)
{
    hv_wdt_suspend_ts = 0;
    hv_wdt_pet();
    hv_wdt_enabled = true;
    sysop("dsb ish");
}

void hv_wdt_breadcrumb(char c)
{
    u64 cpu = mrs(TPIDR_EL2);
    u64 tmp = hv_wdt_breadcrumbs[cpu];
    tmp <<= 8;
    tmp |= c;
    hv_wdt_breadcrumbs[cpu] = tmp;
    sysop("dmb ish");
}

void hv_wdt_init(void)
{
    char boot_cpu_name[32];

    snprintf(boot_cpu_name, sizeof(boot_cpu_name), "/cpus/cpu%d", boot_cpu_idx);
    int node = adt_path_offset(adt, boot_cpu_name);
    if (node < 0) {
        printf("Error getting %s node\n", boot_cpu_name);
        return;
    }

    u64 reg[2];
    if (ADT_GETPROP_ARRAY(adt, node, "cpu-uttdbg-reg", reg) < 0) {
        printf("Error getting cpu-uttdbg-reg property\n");
        return;
    }

    cpu_dbg_base = reg[0];
}

void hv_wdt_start(int cpu)
{
    if (hv_wdt_active)
        return;

    hv_wdt_cpu = cpu;
    memset((void *)hv_wdt_breadcrumbs, 0, sizeof(hv_wdt_breadcrumbs));
    hv_wdt_timeout = mrs(CNTFRQ_EL0) * WDT_TIMEOUT;
    hv_wdt_pet();
    hv_wdt_active = true;
    hv_wdt_enabled = true;
    smp_call4(hv_wdt_cpu, hv_wdt_main, 0, 0, 0, 0);
}

void hv_wdt_stop(void)
{
    if (!hv_wdt_active)
        return;

    hv_wdt_active = false;
    smp_wait(hv_wdt_cpu);
}
