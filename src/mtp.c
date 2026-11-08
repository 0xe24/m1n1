/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MTP (keyboard/trackpad coprocessor) HID service, polled, for proxy tests and the HV.
 *
 * Boots the MTP RTKit (DART streams 0-3: 0 translates, 1-3 remapped onto 0), then speaks the
 * dockchannel HID protocol over the MTP FIFO: comm interface events (init with HID
 * descriptors, ready, GPIO requests), interface enable, STM device ID, multi-touch firmware
 * upload and AFE power-up. Input reports of the HID interfaces are queued for a consumer.
 *
 * Protocol knowledge from our J813 Linux bring-up (dockchannel-hid with the M5 power-state
 * changes, NOTES 2026-11-01/02); this is an independent polled implementation for m1n1.
 */

#include "mtp.h"
#include "adt.h"
#include "asc.h"
#include "dapf.h"
#include "dart.h"
#include "iova.h"
#include "malloc.h"
#include "rtkit.h"
#include "smc.h"
#include "string.h"
#include "utils.h"

#define MTP_ASC_PATH  "/arm-io/mtp"
#define MTP_DART_PATH "/arm-io/dart-mtp"
#define MTP_DC_PATH   "/arm-io/dockchannel-mtp"

/* dockchannel FIFO (config = ADT reg 2, data = ADT reg 3) */
#define DATA_TX8      0x4
#define DATA_TX32     0x10
#define DATA_TX_FREE  0x14
#define DATA_RX8      0x1c
#define DATA_RX32     0x28
#define DATA_RX_COUNT 0x2c

#define DART_T8110_TCR(sid)       (0x1000 + 4 * (sid))
#define DART_T8110_ENABLE_STREAMS 0xc00
#define TCR_REMAP_EN              BIT(7)

#define CHANNEL_CMD    0x11
#define CHANNEL_REPORT 0x12

#define TYPE_INPUT   0 /* HID report types: input 0, output 1, feature 2 */
#define TYPE_FEATURE 2
#define REQ_SET      0
#define REQ_GET      1
#define FLAGS(t, r)  (((t) << 6) | (r))

#define EVENT_GPIO_CMD 0xa0
#define EVENT_INIT     0xf0
#define EVENT_READY    0xf1

#define INIT_HID_DESCRIPTOR 0
#define INIT_GPIO_REQUEST   1
#define INIT_TERMINATOR     2

#define CMD_POWER_STATE  0x40
#define CMD_SEND_FW      0x95
#define CMD_ENABLE_IFACE 0xb4
#define CMD_ACK_GPIO     0xa1

#define STM_REPORT_ID 0x10

#define MAX_IFACES 16
#define MAX_PKT    (0xffff + 4)
#define REPORT_Q   64

struct dchid_hdr {
    u8 hdr_len;
    u8 channel;
    u16 length;
    u8 seq;
    u8 iface;
    u16 pad;
} PACKED;

struct dchid_subhdr {
    u8 flags;
    u8 unk;
    u16 length;
    u32 retcode;
} PACKED;

struct dchid_init_hdr {
    u8 type;
    u8 unk1;
    u8 unk2;
    u8 iface;
    char name[16];
    u8 more_packets;
    u8 unkpad;
} PACKED;

struct mtp_iface {
    bool present;
    char name[16];
    u8 tx_seq;
    bool init_done; /* last init packet seen */
    bool enabled;   /* CMD_ENABLE_IFACE acked */
    bool ready;     /* EVENT_READY */
    bool started;   /* firmware/AFE done (multi-touch) */
    u16 gpio_id;
    char gpio_name[32];
    u8 desc[MTP_MAX_DESC];
    u32 desc_len;
};

struct mtp_report {
    u8 iface;
    u16 len;
    u8 data[MTP_MAX_REPORT];
};

static struct {
    bool up;
    asc_dev_t *asc;
    dart_dev_t *dart;
    iova_domain_t *iovad;
    rtkit_dev_t *rtk;
    smc_dev_t *smc;
    u64 dart_base, cfg, data;
    struct mtp_iface ifaces[MAX_IFACES];
    bool id_ready;
    struct mtp_device_id devid;
    /* outstanding command */
    int out_iface, out_report;
    u8 out_flags;
    bool out_done;
    u32 out_retcode;
    u8 *out_resp;
    size_t out_resp_size;
    /* deferred GPIO request from the comm interface */
    bool gpio_pending;
    u8 gpio_cmd[16];
    u32 gpio_len;
    /* multi-touch firmware (host supplied, without the file header) */
    const void *fw;
    size_t fw_size;
    u32 fw_iface_offset;
    struct mtp_report q[REPORT_Q];
    u32 q_head, q_tail, q_dropped;
    u8 pkt[MAX_PKT];
    struct mtp_stats stats;
} m;

/* ---- dockchannel FIFO ---- */

static bool dc_send(const void *buf, size_t len)
{
    const u8 *p = buf;
    u64 deadline = mrs(CNTPCT_EL0) + mrs(CNTFRQ_EL0);
    while (len) {
        u32 free = read32(m.data + DATA_TX_FREE);
        if (!free) {
            if (mrs(CNTPCT_EL0) > deadline)
                return false;
            continue;
        }
        if (len >= 4 && free >= 4) {
            u32 w;
            memcpy(&w, p, 4);
            write32(m.data + DATA_TX32, w);
            p += 4;
            len -= 4;
        } else {
            write32(m.data + DATA_TX8, *p++);
            len--;
        }
    }
    return true;
}

static bool dc_recv(void *buf, size_t len, u64 timeout_us)
{
    u8 *p = buf;
    u64 deadline = mrs(CNTPCT_EL0) + mrs(CNTFRQ_EL0) / 1000000 * timeout_us;
    while (len) {
        u32 avail = read32(m.data + DATA_RX_COUNT);
        if (!avail) {
            if (mrs(CNTPCT_EL0) > deadline)
                return false;
            continue;
        }
        if (len >= 4 && avail >= 4) {
            u32 w = read32(m.data + DATA_RX32);
            memcpy(p, &w, 4);
            p += 4;
            len -= 4;
        } else {
            *p++ = read32(m.data + DATA_RX8) >> 8;
            len--;
        }
    }
    return true;
}

static u32 csum(const void *buf, size_t len)
{
    const u8 *p = buf;
    u32 sum = 0;
    for (; len >= 4; len -= 4, p += 4) {
        u32 w;
        memcpy(&w, p, 4);
        sum += w;
    }
    return sum;
}

/* ---- protocol ---- */

static bool dchid_send(int iface, u8 flags, const void *msg, size_t size)
{
    struct {
        struct dchid_hdr hdr;
        struct dchid_subhdr sub;
    } PACKED h;
    u8 tail[4] = {0};
    size_t wsize = size & ~3UL, tsize = size - wsize;
    u32 sum = 0xffffffff;

    memset(&h, 0, sizeof(h));
    h.hdr.hdr_len = sizeof(h.hdr);
    h.hdr.channel = CHANNEL_CMD;
    h.hdr.length = ALIGN_UP(size, 4) + sizeof(h.sub);
    h.hdr.seq = m.ifaces[iface].tx_seq;
    h.hdr.iface = iface;
    h.sub.flags = flags;
    h.sub.length = size;
    memcpy(tail, (const u8 *)msg + wsize, tsize);

    sum -= csum(&h, sizeof(h)) + csum(msg, wsize) + (tsize ? csum(tail, 4) : 0);
    return dc_send(&h, sizeof(h)) && dc_send(msg, wsize) && (!tsize || dc_send(tail, 4)) &&
           dc_send(&sum, 4);
}

static void handle_packet(void);

/* Synchronous command; incoming events are only recorded while it waits. */
static int dchid_cmd(int iface, u8 type, u8 req, const void *data, size_t size, void *resp,
                     size_t resp_size)
{
    m.out_iface = iface;
    m.out_report = *(const u8 *)data;
    m.out_flags = FLAGS(type, req);
    m.out_done = false;
    m.out_retcode = 0;
    m.out_resp = resp;
    m.out_resp_size = resp_size;

    int ret = -1;
    if (dchid_send(iface, m.out_flags, data, size)) {
        u64 deadline = mrs(CNTPCT_EL0) + mrs(CNTFRQ_EL0); /* 1 s */
        while (!m.out_done && mrs(CNTPCT_EL0) < deadline)
            handle_packet();
        if (!m.out_done) {
            printf("MTP: %s command 0x%02x timed out\n", m.ifaces[iface].name, m.out_report);
            m.stats.cmd_timeouts++;
        } else if (m.out_retcode) {
            printf("MTP: %s command 0x%02x failed: 0x%x\n", m.ifaces[iface].name, m.out_report,
                   m.out_retcode);
        } else {
            ret = m.out_resp_size;
        }
    }
    m.ifaces[iface].tx_seq++;
    m.out_report = -1;
    m.out_resp = NULL;
    return ret;
}

static int comm_cmd(const void *cmd, size_t size)
{
    return dchid_cmd(0, TYPE_FEATURE, REQ_SET, cmd, size, NULL, 0);
}

static void handle_ack(int iface, struct dchid_hdr *hdr, u8 *data)
{
    struct dchid_subhdr *sub = (void *)data;
    u8 *payload = data + sizeof(*sub);

    if (sub->length + sizeof(*sub) > hdr->length || sub->length < 1)
        return;
    if (iface != m.out_iface || sub->flags != m.out_flags || hdr->seq != m.ifaces[iface].tx_seq ||
        payload[0] != m.out_report) {
        m.stats.stray_acks++;
        return;
    }
    if (m.out_resp && m.out_resp_size)
        memcpy(m.out_resp, payload + 1, min((size_t)sub->length - 1, m.out_resp_size));
    m.out_resp_size = sub->length;
    m.out_retcode = sub->retcode;
    m.out_done = true;
}

static void handle_init(u8 *data, size_t len)
{
    struct dchid_init_hdr *h = (void *)data;
    if (len < sizeof(*h) || h->iface >= MAX_IFACES)
        return;
    struct mtp_iface *f = &m.ifaces[h->iface];
    if (!f->present) {
        f->present = true;
        memcpy(f->name, h->name, sizeof(f->name) - 1);
    }
    data += sizeof(*h);
    len -= sizeof(*h);
    while (len >= 4) {
        u16 type = data[0] | (data[1] << 8), blen = data[2] | (data[3] << 8);
        data += 4;
        len -= 4;
        if (blen > len)
            break;
        if (type == INIT_HID_DESCRIPTOR && blen <= sizeof(f->desc)) {
            memcpy(f->desc, data, blen);
            f->desc_len = blen;
        } else if (type == INIT_GPIO_REQUEST && blen >= 4) {
            f->gpio_id = data[2] | (data[3] << 8);
            memcpy(f->gpio_name, data + 4, min((size_t)blen - 4, sizeof(f->gpio_name) - 1));
        }
        data += blen;
        len -= blen;
        if (type == INIT_TERMINATOR)
            break;
    }
    if (!h->more_packets)
        f->init_done = true;
}

static void handle_event(u8 *data, size_t len)
{
    switch (data[0]) {
        case EVENT_INIT:
            handle_init(data, len);
            break;
        case EVENT_READY:
            if (len >= 2 && data[1] < MAX_IFACES)
                m.ifaces[data[1]].ready = true;
            break;
        case EVENT_GPIO_CMD:
            /* answered from mtp_poll(), outside the packet handler */
            if (len <= sizeof(m.gpio_cmd)) {
                memcpy(m.gpio_cmd, data, len);
                m.gpio_len = len;
                m.gpio_pending = true;
            }
            break;
    }
}

static void queue_report(int iface, u8 *data, size_t len)
{
    if (len > MTP_MAX_REPORT) {
        m.stats.long_reports++;
        len = MTP_MAX_REPORT;
    }
    u32 next = (m.q_head + 1) % REPORT_Q;
    if (next == m.q_tail) {
        m.q_dropped++;
        return;
    }
    m.q[m.q_head].iface = iface;
    m.q[m.q_head].len = len;
    memcpy(m.q[m.q_head].data, data, len);
    m.q_head = next;
    m.stats.reports++;
}

/* Handle at most one packet if one is waiting. */
static void handle_packet(void)
{
    struct dchid_hdr hdr;
    if (read32(m.data + DATA_RX_COUNT) < sizeof(hdr))
        return;
    if (!dc_recv(&hdr, sizeof(hdr), 100000) || hdr.hdr_len != sizeof(hdr) ||
        !dc_recv(m.pkt, hdr.length + 4, 100000)) {
        m.stats.rx_errors++;
        return;
    }
    if (csum(&hdr, sizeof(hdr)) + csum(m.pkt, hdr.length + 4) != 0xffffffff) {
        m.stats.csum_errors++;
        return;
    }
    m.stats.packets++;
    if (hdr.iface >= MAX_IFACES)
        return;
    if (hdr.channel == CHANNEL_CMD) {
        handle_ack(hdr.iface, &hdr, m.pkt);
        return;
    }
    struct dchid_subhdr *sub = (void *)m.pkt;
    if (sub->length + sizeof(*sub) > hdr.length || (sub->flags >> 6) != TYPE_INPUT)
        return;
    if (hdr.iface == 0)
        handle_event(m.pkt + sizeof(*sub), sub->length);
    else
        queue_report(hdr.iface, m.pkt + sizeof(*sub), sub->length);
}

/* ---- interface bring-up ---- */

static u32 smc_gpio_key(const char *name)
{
    /* J813 ADT: multi-touch function-afe-reset = gP1c, stm function-stm-reset = gP1d */
    if (!strcmp(name, "afe-reset"))
        return 0x67503163;
    if (!strcmp(name, "stm-reset"))
        return 0x67503164;
    return 0;
}

/* Active-low reset: asserted = output 0 */
static bool smc_reset(u32 key, bool assert)
{
    if (!m.smc || !key)
        return false;
    return smc_write_u32(m.smc, key, (1 << 24) | (assert ? 0 : 1)) >= 0;
}

static void answer_gpio(void)
{
    m.gpio_pending = false;
    u8 iface = m.gpio_cmd[1], gpio = m.gpio_cmd[2], cmd = m.gpio_cmd[4];
    u32 retcode = 0xe000f00d;
    if (iface < MAX_IFACES && m.ifaces[iface].gpio_id == gpio && cmd == 3) {
        u32 key = smc_gpio_key(m.ifaces[iface].gpio_name);
        if (smc_reset(key, true)) {
            mdelay(10);
            smc_reset(key, false);
            retcode = 0;
        }
    }
    printf("MTP: GPIO request iface %d gpio %d (%s) cmd %d -> 0x%x\n", iface, gpio,
           iface < MAX_IFACES ? m.ifaces[iface].gpio_name : "?", cmd, retcode);
    u8 ack[5 + sizeof(m.gpio_cmd)];
    ack[0] = CMD_ACK_GPIO;
    memcpy(&ack[1], &retcode, 4);
    memcpy(&ack[5], m.gpio_cmd, m.gpio_len);
    comm_cmd(ack, 5 + m.gpio_len);
}

static int power_state(int iface, u8 state, u8 phase)
{
    u8 msg[] = {CMD_POWER_STATE, 2, iface, state, phase, 0, 0, 0, 0};
    return comm_cmd(msg, sizeof(msg));
}

static bool start_multitouch(int iface)
{
    if (!m.fw || !m.fw_size) {
        printf("MTP: no multi-touch firmware supplied, trackpad stays off\n");
        return false;
    }
    void *buf = memalign(SZ_16K, ALIGN_UP(m.fw_size, SZ_16K));
    if (!buf)
        return false;
    memcpy(buf, m.fw, m.fw_size);
    if (m.fw_iface_offset)
        ((u8 *)buf)[m.fw_iface_offset] = iface;
    u64 dva = iova_alloc(m.iovad, ALIGN_UP(m.fw_size, SZ_16K));
    if (!dva || dart_map(m.dart, dva, buf, ALIGN_UP(m.fw_size, SZ_16K)) < 0) {
        printf("MTP: firmware DMA map failed\n");
        return false;
    }
    sysop("dsb sy");
    struct {
        u8 cmd, unk1, unk2, iface;
        u64 addr;
        u32 size;
    } PACKED msg = {CMD_SEND_FW, 2, 0, iface, dva, m.fw_size};
    if (comm_cmd(&msg, sizeof(msg)) < 0)
        return false;
    /* AFE power-up as on macOS 27: off/did, on/will, AFE reset 50 ms, on/did */
    if (power_state(iface, 0, 1) < 0 || power_state(iface, 2, 0) < 0)
        return false;
    u32 key = smc_gpio_key("afe-reset");
    smc_reset(key, true);
    mdelay(50);
    smc_reset(key, false);
    return power_state(iface, 2, 1) >= 0;
}

static void bring_up(void)
{
    if (m.gpio_pending)
        answer_gpio();
    for (int i = 1; i < MAX_IFACES; i++) {
        struct mtp_iface *f = &m.ifaces[i];
        if (!f->present || !f->init_done)
            continue;
        bool is_stm = !strcmp(f->name, "stm");
        if (!f->enabled && (m.id_ready || is_stm)) {
            u8 msg[] = {CMD_ENABLE_IFACE, i};
            f->enabled = comm_cmd(msg, sizeof(msg)) >= 0;
            printf("MTP: enable %s (iface %d, desc %d bytes): %s\n", f->name, i, f->desc_len,
                   f->enabled ? "ok" : "failed");
            if (!f->enabled)
                f->init_done = false; /* do not retry endlessly */
        }
        if (f->enabled && f->ready && is_stm && !m.id_ready) {
            u8 rid = STM_REPORT_ID;
            if (dchid_cmd(i, TYPE_FEATURE, REQ_GET, &rid, 1, &m.devid, sizeof(m.devid)) <
                (int)sizeof(m.devid))
                m.devid.vendor_id = 0x05ac;
            m.id_ready = true;
            printf("MTP: device id %04x:%04x version %04x keyboard type %d\n", m.devid.vendor_id,
                   m.devid.product_id, m.devid.version_number, m.devid.keyboard_type);
        }
        if (f->enabled && !f->started && !strcmp(f->name, "multi-touch")) {
            f->started = true;
            printf("MTP: multi-touch start: %s\n", start_multitouch(i) ? "ok" : "failed");
        }
    }
}

/* ---- public ---- */

void mtp_set_firmware(const void *fw, size_t size)
{
    /* Linux-style container: magic 'HIDF', version 1, hdr_length, data_length, iface_offset */
    const u32 *h = fw;
    if (size >= 20 && h[0] == 0x46444948 && h[1] == 1 && h[2] <= size && h[2] + h[3] <= size) {
        m.fw = (const u8 *)fw + h[2];
        m.fw_size = h[3];
        m.fw_iface_offset = h[4];
    } else {
        m.fw = fw;
        m.fw_size = size;
        m.fw_iface_offset = 0;
    }
}

int mtp_init(void)
{
    if (m.up)
        return 0;
    const void *fw = m.fw;
    size_t fw_size = m.fw_size;
    u32 fw_off = m.fw_iface_offset;
    memset(&m, 0, offsetof(typeof(m), pkt));
    m.fw = fw;
    m.fw_size = fw_size;
    m.fw_iface_offset = fw_off;
    m.out_report = -1;
    strcpy(m.ifaces[0].name, "comm");
    m.ifaces[0].present = true;

    int path[8];
    int node = adt_path_offset_trace(adt, MTP_DC_PATH, path);
    if (node < 0 || adt_get_reg(adt, path, "reg", 2, &m.cfg, NULL) ||
        adt_get_reg(adt, path, "reg", 3, &m.data, NULL)) {
        printf("MTP: no %s\n", MTP_DC_PATH);
        return -1;
    }
    node = adt_path_offset_trace(adt, MTP_DART_PATH, path);
    if (node < 0 || adt_get_reg(adt, path, "reg", 0, &m.dart_base, NULL))
        return -1;

    m.smc = smc_shared();
    if (!m.smc)
        printf("MTP: SMC unavailable, GPIO resets will fail\n");

    if (dapf_init(MTP_DART_PATH, 1) < 0)
        printf("MTP: DAPF init failed (continuing)\n");
    m.dart = dart_init_adt(MTP_DART_PATH, 0, 0, false);
    if (!m.dart)
        goto err;
    /* Streams 1-3 (MTP's other DMA masters) remap onto stream 0 */
    for (int sid = 1; sid <= 3; sid++) {
        write32(m.dart_base + DART_T8110_TCR(sid), TCR_REMAP_EN);
        write32(m.dart_base + DART_T8110_ENABLE_STREAMS, BIT(sid));
    }
    m.iovad = iovad_init(0x2000000, 0x20000000); /* base must be 32 MiB aligned */
    m.asc = asc_init(MTP_ASC_PATH);
    if (!m.iovad || !m.asc)
        goto err;
    m.rtk = rtkit_init("mtp", m.asc, m.dart, m.iovad, NULL, false);
    if (!m.rtk)
        goto err;
    /* drop stale FIFO contents from before the boot */
    while (read32(m.data + DATA_RX_COUNT))
        read32(m.data + DATA_RX8);
    if (!rtkit_boot(m.rtk)) {
        printf("MTP: RTKit boot failed\n");
        goto err;
    }
    m.up = true;
    printf("MTP: RTKit up, FIFO cfg 0x%lx data 0x%lx\n", m.cfg, m.data);
    return 0;

err:
    printf("MTP: init failed\n");
    mtp_shutdown();
    return -1;
}

/* Service the coprocessor: RTKit messages, FIFO packets, pending bring-up steps. */
void mtp_poll(void)
{
    if (!m.up)
        return;
    struct rtkit_message msg;
    while (rtkit_can_recv(m.rtk) && rtkit_recv(m.rtk, &msg) > 0)
        m.stats.rtkit_msgs++;
    for (int i = 0; i < 32 && read32(m.data + DATA_RX_COUNT) >= sizeof(struct dchid_hdr); i++)
        handle_packet();
    bring_up();
}

int mtp_get_report(struct mtp_report_out *out)
{
    if (m.q_tail == m.q_head)
        return 0;
    struct mtp_report *r = &m.q[m.q_tail];
    out->iface = r->iface;
    out->len = r->len;
    memcpy(out->data, r->data, r->len);
    m.q_tail = (m.q_tail + 1) % REPORT_Q;
    return 1;
}

int mtp_get_iface(int index, struct mtp_iface_info *info)
{
    if (index < 0 || index >= MAX_IFACES || !m.ifaces[index].present)
        return -1;
    struct mtp_iface *f = &m.ifaces[index];
    memset(info, 0, sizeof(*info));
    memcpy(info->name, f->name, sizeof(info->name));
    info->flags = f->init_done | (f->enabled << 1) | (f->ready << 2) | (f->started << 3);
    info->desc_len = f->desc_len;
    memcpy(info->desc, f->desc, f->desc_len);
    return 0;
}

void mtp_get_stats(struct mtp_stats *st)
{
    *st = m.stats;
    st->dropped = m.q_dropped;
    st->devid = m.devid;
}

void mtp_shutdown(void)
{
    if (m.rtk) {
        if (m.up)
            rtkit_sleep(m.rtk);
        rtkit_free(m.rtk);
    }
    if (m.asc)
        asc_free(m.asc);
    if (m.iovad)
        iovad_shutdown(m.iovad, m.dart);
    if (m.dart)
        dart_shutdown(m.dart);
    /* m.smc is the shared SMC connection: not shut down here */
    m.rtk = NULL;
    m.asc = NULL;
    m.iovad = NULL;
    m.dart = NULL;
    m.smc = NULL;
    m.up = false;
}
