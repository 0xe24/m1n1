/* SPDX-License-Identifier: MIT */
#ifndef HV_VNVME_H
#define HV_VNVME_H
#include "types.h"
#define VNVME_ALLOW_WRITE BIT(0)
/* Test mode without ALLOW_WRITE: writes are validated and completed but never reach ANS */
#define VNVME_DISCARD_WRITE BIT(1)
/* Host-only configuration. IPAs must identify guest RAM; LBAs are 4096-byte ANS blocks. */
struct hv_vnvme_conf {
    u64 ecam;      /* one PCI bus, 1 MiB */
    u64 mmio_base; /* identity PCI bus/CPU BAR allocation aperture */
    u64 mmio_size;
    u64 ram_base;
    u64 ram_size;
    u64 lba_base;
    u64 lba_count;
    u32 intid; /* vGIC SPI, INTx A */
    u32 flags; /* zero = read only; cannot be changed by the guest */
};
int hv_map_vnvme(const struct hv_vnvme_conf *conf);
/* Caller holds the HV big lock or has paused the guest. Idempotent, before normal reboot. */
void hv_vnvme_shutdown(void);
void hv_vnvme_poll(void);
#endif
