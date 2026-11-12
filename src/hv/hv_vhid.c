/* SPDX-License-Identifier: MIT */
/*
 * Paravirtual HID devices for Windows guests: forward the internal keyboard/trackpad (MTP
 * service, src/mtp.c) to the guest. One ACPI device per exported HID interface (Windows will not
 * share a memory window or an interrupt between two devices): device d has its register block
 * at mmio_base + d * 0x4000 and SPI intid + d; reports go to a ring in guest RAM.
 * Guest driver: tools/windrv/m5hid.
 *
 * Registers of one device (32-bit):
 *   0x00 MAGIC 'M5HD'          0x04 VERSION (1)        0x08 NDEV (1: this device)
 *   0x0c CTRL  bit0 reports on, bit1 IRQ enable
 *   0x10 RING_LO / 0x14 RING_HI: guest PA of the ring (8-byte aligned, guest RAM)
 *   0x18 RING_N: entries (power of two, <= 1024), entry = struct vhid_entry (272 bytes)
 *   0x20 PROD (RO, next slot the HV fills)    0x24 CONS (guest: next slot it reads)
 *   0x28 DROPPED (RO)
 *   0x34 DESC_LEN (RO)   0x38 BUF_LO / 0x3c BUF_HI: guest PA for a descriptor copy
 *   0x40 COPY: write 1 = copy this device's HID descriptor to BUF (<= 1024 bytes)
 *   0x44 VID_PID (RO, vid << 16 | pid)   0x48 VERSION_NUMBER (RO)   0x4c KIND (RO: 1 kbd, 2 tp)
 * IRQ level = CTRL.IRQ && PROD != CONS.
 */

#include "hv_vhid.h"
#include "mtp.h"
#include "string.h"
#include "utils.h"
#include "hv.h"
#include "hv_vpower.h"

#define REG_MAGIC   0x00
#define REG_VERSION 0x04
#define REG_NDEV    0x08
#define REG_CTRL    0x0c
#define REG_RING_LO 0x10
#define REG_RING_HI 0x14
#define REG_RING_N  0x18
#define REG_PROD    0x20
#define REG_CONS    0x24
#define REG_DROPPED 0x28
#define REG_DESCLEN 0x34
#define REG_BUF_LO  0x38
#define REG_BUF_HI  0x3c
#define REG_COPY    0x40
#define REG_VIDPID  0x44
#define REG_VERNUM  0x48
#define REG_KIND    0x4c
#define REG_DEBUG   0x60 /* guest driver trace: written values are printed */

#define CTRL_ON  BIT(0)
#define CTRL_IRQ BIT(1)

#define MMIO_SIZE 0x4000
#define MAX_DEV   2

struct vhid_entry {
    u16 dev;
    u16 len;
    u32 pad;
    u8 data[MTP_MAX_REPORT];
    u64 timestamp;
} PACKED;

struct vdev {
    int mtp_iface; /* MTP interface index */
    u32 kind;
    u32 ctrl, ring_n, prod, cons, dropped;
    u64 ring, buf;
    bool irq;
};

static struct {
    bool active;
    struct hv_vhid_conf conf;
    struct vdev dev[MAX_DEV];
    u32 ndev;
    struct mtp_iface_info info;
} vh;

/* consumer-control collection appended to the keyboard descriptor (see kbd_report) */
static const u8 kbd_extra_desc[] = {
    0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x60, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01,
    0x95, 0x08, 0x09, 0xb6, 0x09, 0xcd, 0x09, 0xb5, 0x09, 0xe2, 0x09, 0xea, 0x09, 0xe9,
    0x09, 0x70, 0x09, 0x6f, 0x81, 0x02, 0xc0,
};

static bool range_in(u64 addr, u64 len, u64 base, u64 size)
{
    return len && addr >= base && len <= size && addr - base <= size - len;
}

/* Guest RAM only (identity mapped, not carved out or hooked) */
static bool guest_mem(u64 addr, u64 len)
{
    if (!range_in(addr, len, vh.conf.ram_base, vh.conf.ram_size))
        return false;
    for (u64 p = addr & ~0x3fffUL; p < addr + len; p += 0x4000)
        if (!hv_pt_is_ram(p) || (hv_pt_walk(p) & ~0x3fffUL) != p)
            return false;
    return true;
}

static void update_irq(int d)
{
    struct vdev *v = &vh.dev[d];
    bool level = (v->ctrl & CTRL_IRQ) && v->ring && v->prod != v->cons;
    if (level != v->irq) {
        v->irq = level;
        hv_vgic_set_irq(vh.conf.intid + d, level);
    }
}

static bool ring_valid(struct vdev *v)
{
    return v->ring && v->ring_n && guest_mem(v->ring, (u64)v->ring_n * sizeof(struct vhid_entry));
}

static void push(int d, const struct mtp_report_out *r)
{
    struct vdev *v = &vh.dev[d];
    if (!(v->ctrl & CTRL_ON) || !ring_valid(v))
        return;
    if (((v->prod + 1) & (v->ring_n - 1)) == (v->cons & (v->ring_n - 1))) {
        v->dropped++;
        return;
    }
    struct vhid_entry *e = (void *)(v->ring + (u64)(v->prod & (v->ring_n - 1)) * sizeof(*e));
    e->dev = d;
    e->len = r->len;
    e->pad = 0;
    memcpy(e->data, r->data, r->len);
    e->timestamp = mrs(CNTPCT_EL0);
    sysop("dmb ish");
    v->prod = (v->prod + 1) & (v->ring_n - 1);
}

static u32 read_reg(int d, u32 off)
{
    struct vdev *v = &vh.dev[d];
    struct mtp_stats st;
    switch (off) {
        case REG_MAGIC:
            return 0x44483541; /* 'M5HD' */
        case REG_VERSION:
            return 1;
        case REG_NDEV:
            return 1;
        case REG_CTRL:
            return v->ctrl;
        case REG_RING_LO:
            return v->ring;
        case REG_RING_HI:
            return v->ring >> 32;
        case REG_RING_N:
            return v->ring_n;
        case REG_PROD:
            return v->prod;
        case REG_CONS:
            return v->cons;
        case REG_DROPPED:
            return v->dropped;
        case REG_DESCLEN:
            if (mtp_get_iface(v->mtp_iface, &vh.info))
                return 0;
            return vh.info.desc_len + (v->kind == 1 ? sizeof(kbd_extra_desc) : 0);
        case REG_BUF_LO:
            return v->buf;
        case REG_BUF_HI:
            return v->buf >> 32;
        case REG_VIDPID:
            mtp_get_stats(&st);
            return ((u32)st.devid.vendor_id << 16) | st.devid.product_id;
        case REG_VERNUM:
            mtp_get_stats(&st);
            return st.devid.version_number;
        case REG_KIND:
            return v->kind;
        default:
            return 0;
    }
}

static void write_reg(int d, u32 off, u32 val)
{
    struct vdev *v = &vh.dev[d];
    switch (off) {
        case REG_CTRL:
            v->ctrl = val & (CTRL_ON | CTRL_IRQ);
            break;
        case REG_RING_LO:
            /* Guest pages are 4 KiB: never round the address (an earlier & ~0x3fff made the
             * HV write up to 12 KiB below the guest's ring). guest_mem() checks every page. */
            v->ring = (v->ring & ~0xffffffffUL) | (val & ~7U);
            v->prod = v->cons = 0;
            break;
        case REG_RING_HI:
            v->ring = (v->ring & 0xffffffffUL) | ((u64)val << 32);
            v->prod = v->cons = 0;
            break;
        case REG_RING_N:
            v->ring_n = (val && val <= 1024 && !(val & (val - 1))) ? val : 0;
            v->prod = v->cons = 0;
            break;
        case REG_CONS:
            if (v->ring_n)
                v->cons = val & (v->ring_n - 1);
            break;
        case REG_BUF_LO:
            v->buf = (v->buf & ~0xffffffffUL) | val;
            break;
        case REG_BUF_HI:
            v->buf = (v->buf & 0xffffffffUL) | ((u64)val << 32);
            break;
        case REG_DEBUG:
            printf("vHID%d: guest 0x%08x\n", d, val);
            break;
        case REG_COPY:
            if (val == 1 && !mtp_get_iface(v->mtp_iface, &vh.info) &&
                guest_mem(v->buf, MTP_MAX_DESC))
            {
                memcpy((void *)v->buf, vh.info.desc, vh.info.desc_len);
                if (v->kind == 1 && vh.info.desc_len + sizeof(kbd_extra_desc) <= MTP_MAX_DESC)
                    memcpy((void *)(v->buf + vh.info.desc_len), kbd_extra_desc,
                           sizeof(kbd_extra_desc));
            }
            break;
    }
    update_irq(d);
}

static bool mmio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 rel = addr - vh.conf.mmio_base;
    u32 d = rel / MMIO_SIZE, off = rel % MMIO_SIZE;
    if (width != 2 || (off & 3) || d >= vh.ndev) {
        if (!write)
            *val = 0;
        return true;
    }
    if (write)
        write_reg(d, off, *val);
    else
        *val = read_reg(d, off);
    return true;
}

int hv_map_vhid(const struct hv_vhid_conf *conf)
{
    if (vh.active || !conf || (conf->mmio_base & 0x3fff) || conf->intid < 32 ||
        conf->intid + MAX_DEV > 1020 || !conf->ram_size)
        return -1;
    memset(&vh, 0, sizeof(vh));
    vh.conf = *conf;
    /* Exported devices: 0 keyboard, 1 trackpad (multi-touch); ACPI matches this order */
    static const char *const names[MAX_DEV] = {"keyboard", "multi-touch"};
    for (int d = 0; d < MAX_DEV; d++) {
        vh.dev[d].mtp_iface = -1;
        for (int i = 0; i < 16; i++)
            if (!mtp_get_iface(i, &vh.info) && !strcmp(vh.info.name, names[d]) &&
                vh.info.desc_len) {
                vh.dev[d].mtp_iface = i;
                vh.dev[d].kind = d + 1;
                break;
            }
    }
    vh.ndev = MAX_DEV; /* absent interfaces read DESC_LEN 0 */
    if (vh.dev[0].mtp_iface < 0 && vh.dev[1].mtp_iface < 0) {
        printf("vHID: no MTP HID interfaces (run mtp_init first)\n");
        return -1;
    }
    if (hv_map_hook(conf->mmio_base, mmio_hook, MMIO_SIZE * MAX_DEV) < 0)
        return -1;
    vh.active = true;
    printf("vHID: MMIO 0x%lx, SPI %u.., keyboard iface %d, trackpad iface %d\n", conf->mmio_base,
           conf->intid, vh.dev[0].mtp_iface, vh.dev[1].mtp_iface);
    return 0;
}

/*
 * Trackpad: the MTP multi-touch interface sends Apple raw frames (report 0x75, not declared in
 * its own HID descriptor): 38-byte header (click at 23) + 30 bytes per finger
 * (s16 abs_x at 4, abs_y at 6, touch_major at 18). Until a Precision Touchpad path exists, turn
 * them into the descriptor's standard mouse report (ID 2: buttons, dx, dy, 4 bytes padding) by
 * following the first touching finger. Format from our J813 Linux bring-up (hid-magicmouse MTP).
 */
#define TP_HDR    38
#define TP_FINGER 30
#define TP_DIV    10 /* trackpad units per mouse count */
static struct {
    bool seen[16];
    s32 x[16], y[16]; /* last position per contact ID */
    s32 rx, ry;       /* remainder below one mouse count */
    u8 buttons;       /* last reported mouse buttons */
    u8 pressed;       /* button chosen when the pad went down (1 left, 2 right), until release */
} tp;

/* debug: last raw frame and counters (frames, frames with a touching finger, reports pushed) */
u8 hv_vhid_tp_last[MTP_MAX_REPORT];
u8 hv_vhid_tp_slide[MTP_MAX_REPORT], hv_vhid_tp_press[MTP_MAX_REPORT]; /* fingers, button up/down */
u32 hv_vhid_tp_lens[2];
u32 hv_vhid_tp_stats[4];

static s16 le16s(const u8 *p)
{
    return (s16)(p[0] | (p[1] << 8));
}

static void tp_frame(int d, const struct mtp_report_out *r)
{
    hv_vhid_tp_stats[0]++;
    hv_vhid_tp_stats[3] = r->len;
    memcpy(hv_vhid_tp_last, r->data, min((u32)r->len, (u32)MTP_MAX_REPORT));
    if (r->len < TP_HDR || r->data[0] != 0x75)
        return;
    /* The header's count byte is not the number of records: use the frame length. Several
     * contacts are normal (resting thumb/palm while another finger moves): follow whichever
     * contact moved most since the last frame, matched by contact ID (low byte of word 0). */
    u32 n = (r->len - TP_HDR) / TP_FINGER;
    u8 buttons = r->data[23] & 1; /* Linux tp_header: report ID at 0, buttons at 23 */
    if (n) {
        memcpy(buttons ? hv_vhid_tp_press : hv_vhid_tp_slide, r->data, min((u32)r->len, (u32)MTP_MAX_REPORT));
        hv_vhid_tp_lens[buttons] = r->len;
    }
    bool now[16] = {false};
    s32 best = 0, bdx = 0, bdy = 0;
    for (u32 i = 0; i < n; i++) {
        const u8 *c = &r->data[TP_HDR + i * TP_FINGER];
        u32 id = c[0] & 15;
        if (!le16s(c + 18))
            continue; /* not touching */
        hv_vhid_tp_stats[1]++;
        s32 x = le16s(c + 4), y = le16s(c + 6);
        if (tp.seen[id]) {
            s32 ddx = x - tp.x[id], ddy = -(y - tp.y[id]); /* trackpad Y grows upwards */
            s32 mag = (ddx < 0 ? -ddx : ddx) + (ddy < 0 ? -ddy : ddy);
            if (mag > best) {
                best = mag;
                bdx = ddx;
                bdy = ddy;
            }
        }
        now[id] = true;
        tp.x[id] = x;
        tp.y[id] = y;
    }
    memcpy(tp.seen, now, sizeof(now));
    /* Pad click: with two or more fingers on the pad it is a right click (decided at the press,
     * kept until the release) */
    u32 touching = 0;
    for (u32 i = 0; i < 16; i++)
        touching += now[i];
    if (!buttons)
        tp.pressed = 0;
    else if (!tp.pressed)
        tp.pressed = touching >= 2 ? 2 : 1;
    buttons = tp.pressed;
    tp.rx += bdx;
    tp.ry += bdy;
    s32 dx = tp.rx / TP_DIV, dy = tp.ry / TP_DIV;
    tp.rx -= dx * TP_DIV;
    tp.ry -= dy * TP_DIV;
    if (!best)
        tp.rx = tp.ry = 0;
    if (!dx && !dy && buttons == tp.buttons)
        return;
    tp.buttons = buttons;
    do { /* split large moves into s8 steps */
        s32 sx = dx > 127 ? 127 : dx < -127 ? -127 : dx;
        s32 sy = dy > 127 ? 127 : dy < -127 ? -127 : dy;
        struct mtp_report_out m = {.iface = r->iface, .len = 8};
        m.data[0] = 2;
        m.data[1] = buttons;
        m.data[2] = (u8)sx;
        m.data[3] = (u8)sy;
        push(d, &m);
        hv_vhid_tp_stats[2]++;
        dx -= sx;
        dy -= sy;
    } while (dx || dy);
}

/*
 * Keyboard layer for the M5 Air top row (Linux does this in hid-apple). Report 1 is
 * [1, mods, 0, 6 keys, flags], flags bit 1 = Fn. With Fn the F-keys are plain F1..F12. Without:
 *   F1/F2 brightness -/+ (consumer), Option+F1/F2 keyboard backlight -/+ (HV, not forwarded),
 *   F3 Win+Tab, F4 Win+S, F5 Win+H, F6 (sleep) dropped, F7..F9 prev/play/next, F10..F12 mute/vol.
 * Consumer usages go out as report 0x60, appended to the keyboard's HID descriptor (KBD_EXTRA).
 */
/* consumer bit per F7..F12, F1, F2 (order of kbd_extra_desc) */
enum { C_PREV = 1, C_PLAY = 2, C_NEXT = 4, C_MUTE = 8, C_VOLDN = 16, C_VOLUP = 32, C_BRDN = 64,
       C_BRUP = 128 };
static bool kbd_down[256];
static u8 kbd_consumer;

static void kbd_report(int d, struct mtp_report_out *r)
{
    if (r->len < 10 || r->data[0] != 1) {
        push(d, r);
        return;
    }
    bool fn = r->data[9] & 2, alt = r->data[1] & 0x44;
    bool now[256] = {false};
    for (int i = 3; i < 9; i++)
        now[r->data[i]] = true;
    u8 consumer = 0, add_mods = 0, add_key = 0;
    if (!fn) {
        if (alt && now[0x3a] && !kbd_down[0x3a])
            hv_kbdbl_step(-1);
        if (alt && now[0x3b] && !kbd_down[0x3b])
            hv_kbdbl_step(1);
        if (!alt && now[0x3a]) {
            if (!hv_panel_ready())
                consumer |= C_BRDN;
            else if (!kbd_down[0x3a])
                hv_panel_step(-1);
        }
        if (!alt && now[0x3b]) {
            if (!hv_panel_ready())
                consumer |= C_BRUP;
            else if (!kbd_down[0x3b])
                hv_panel_step(1);
        }
        if (now[0x3c])
            add_mods = 0x08, add_key = 0x2b; /* Win+Tab */
        if (now[0x3d])
            add_mods = 0x08, add_key = 0x16; /* Win+S */
        if (now[0x3e])
            add_mods = 0x08, add_key = 0x0b; /* Win+H */
        static const u8 media[6] = {C_PREV, C_PLAY, C_NEXT, C_MUTE, C_VOLDN, C_VOLUP};
        for (int k = 0; k < 6; k++)
            if (now[0x40 + k])
                consumer |= media[k];
        /* remove the top-row keys from the keyboard report */
        for (int i = 3; i < 9; i++)
            if (r->data[i] >= 0x3a && r->data[i] <= 0x45)
                r->data[i] = 0;
        if (add_key) {
            r->data[1] |= add_mods;
            for (int i = 3; i < 9; i++)
                if (!r->data[i]) {
                    r->data[i] = add_key;
                    break;
                }
        }
    }
    memcpy(kbd_down, now, sizeof(now));
    push(d, r);
    if (consumer != kbd_consumer) {
        kbd_consumer = consumer;
        struct mtp_report_out c = {.iface = r->iface, .len = 2};
        c.data[0] = 0x60;
        c.data[1] = consumer;
        push(d, &c);
    }
}

void hv_vhid_poll(void)
{
    if (!vh.active)
        return;
    mtp_poll();
    struct mtp_report_out r;
    while (mtp_get_report(&r))
        for (u32 d = 0; d < vh.ndev; d++)
            if (vh.dev[d].mtp_iface == r.iface) {
                if (vh.dev[d].kind == 2)
                    tp_frame(d, &r);
                else
                    kbd_report(d, &r);
            }
    for (u32 d = 0; d < vh.ndev; d++)
        update_irq(d);
}
