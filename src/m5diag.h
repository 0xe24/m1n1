/* SPDX-License-Identifier: MIT */

#ifndef M5DIAG_H
#define M5DIAG_H

#include "../build/build_cfg.h"
#include "types.h"
#include "xnuboot.h"

/*
 * M5 (T8142) bring-up diagnostics: paint full-width progress bars straight into the
 * iBoot framebuffer, one slot per init step, so a hang is visible without UART/USB.
 */

enum m5diag_slot {
    M5D_ENTRY = 0,     /* first C code in _start_c: mBoot handed off to m1n1 */
    M5D_WDT,           /* wdt_disable() done */
    M5D_UART,          /* uart_init() */
    M5D_DOCKCHANNEL,   /* dockchannel_uart_init() */
    M5D_DEVINFO,       /* get_device_info() */
    M5D_PRINTF,        /* first printf returned (console TX path works or timed out) */
    M5D_INIT_CPU,      /* init_cpu() */
    M5D_EXC_INIT,      /* dump_boot_args() + exception_initialize() */
    M5D_MAIN,          /* m1n1_main() banner */
    M5D_FIRMWARE,      /* firmware_init() */
    M5D_HEAP,          /* heapblock_init() */
    M5D_MCC,           /* mcc_init() (or skipped) */
    M5D_MMU,           /* mmu_init() */
    M5D_AIC,           /* aic_init() */
    M5D_SMP,           /* smp_init() (or skipped) */
    M5D_PMGR,          /* pmgr_init() */
    M5D_DISPLAY,       /* display_init() + fb_init() */
    M5D_INIT_DONE,     /* cpufreq_fixup() + sep_init() */
    M5D_USB_START,     /* run_actions(): about to bring up USB */
    M5D_PROXY,         /* USB up, entering uartproxy_run() */
    M5D_UART_TIMEOUT = 20,  /* marker: uart0 TX wait timed out */
    M5D_DOCK_TIMEOUT = 21,  /* marker: dockchannel TX wait timed out */
    M5D_SKIPPED = 22,       /* marker: a step was skipped by a diag build flag */
    M5D_REBOOT = 23,        /* marker: flush_and_reboot() reached (exception/panic); halts */
};

#ifdef M5DIAG
void m5diag_bar_ba(struct boot_args *ba, int slot);
void m5diag_bar(int slot);
void m5diag_halt(int slot) __attribute__((noreturn));
#else
static inline void m5diag_bar_ba(struct boot_args *ba, int slot)
{
    (void)ba;
    (void)slot;
}
static inline void m5diag_bar(int slot)
{
    (void)slot;
}
#endif

#endif
