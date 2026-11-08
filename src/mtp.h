/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTP_H
#define MTP_H

#include "types.h"

#define MTP_MAX_DESC   1024
#define MTP_MAX_REPORT 256

struct mtp_device_id {
    u8 unk;
    u16 vendor_id;
    u16 product_id;
    u16 version_number;
    u8 unk2;
    u8 unk3;
    u8 keyboard_type;
    u8 serial_length;
} PACKED;

struct mtp_stats {
    u32 packets, reports, dropped, rtkit_msgs;
    u32 rx_errors, csum_errors, stray_acks, cmd_timeouts, long_reports;
    struct mtp_device_id devid;
} PACKED;

struct mtp_report_out {
    u8 iface;
    u8 pad;
    u16 len;
    u8 data[MTP_MAX_REPORT];
} PACKED;

struct mtp_iface_info {
    char name[16];
    u32 flags; /* bit 0 init done, 1 enabled, 2 ready, 3 started */
    u32 desc_len;
    u8 desc[MTP_MAX_DESC];
} PACKED;

void mtp_set_firmware(const void *fw, size_t size);
int mtp_init(void);
void mtp_poll(void);
int mtp_get_report(struct mtp_report_out *out);
int mtp_get_iface(int index, struct mtp_iface_info *info);
void mtp_get_stats(struct mtp_stats *st);
void mtp_shutdown(void);

#endif
