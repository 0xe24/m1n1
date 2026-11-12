/* SPDX-License-Identifier: MIT */
/*
 * Paravirtual power/lid status for Windows guests: battery, AC and lid state from the SMC
 * (keys as used by our J813 Linux macsmc-power/macsmc-input), cached and refreshed from the HV
 * tick (one key per tick, so register reads never wait for the SMC). The edk2 DSDT reads the
 * registers from ACPI control methods (Control Method Battery, AC adapter, lid) and gets
 * change notifications through a Generic Event Device on a level SPI.
 *
 * Registers (32-bit, read only unless noted):
 *   0x00 MAGIC 'M5PW'   0x04 VALID (bit per key below that has been read successfully)
 *   0x08 AC online (CHIS != 0)       0x0c remaining mAh (B0RM)   0x10 full-charge mAh (B0FC)
 *   0x14 design mAh (B0DC)            0x18 voltage mV (B0AV)      0x1c current mA (B0AC, s16)
 *   0x20 charge % (BUIC)              0x24 cycles (B0CT)          0x28 lid closed (MSLD != 0)
 *   0x2c change sequence              0x30 ACK (write: lower the event line)
 *   0x34 keyboard backlight 0..255 (read/write; also stepped by the HV keyboard layer)
 *   0x38 requested panel brightness 0..100 (read/write, coalesced, serviced by HV tick)
 *   0x3c applied panel brightness 0..100 (read only)
 *   0x40 panel status: bit0 ready, bit1 pending, bit2 failed (latched until reboot)
 */

#include "hv_vpower.h"
#include "adt.h"
#include "display.h"
#include "pmgr.h"
#include "hv.h"
#include "smc.h"
#include "string.h"
#include "utils.h"

#define MMIO_SIZE 0x4000

#define KEY(a, b, c, d) (((u32)(a) << 24) | ((u32)(b) << 16) | ((u32)(c) << 8) | (u32)(d))

enum { K_CHIS, K_B0RM, K_B0FC, K_B0DC, K_B0AV, K_B0AC, K_BUIC, K_B0CT, K_MSLD, K_NUM };

static const struct {
    u32 key;
    u8 size;
} keys[K_NUM] = {
    [K_CHIS] = {KEY('C', 'H', 'I', 'S'), 4}, [K_B0RM] = {KEY('B', '0', 'R', 'M'), 2},
    [K_B0FC] = {KEY('B', '0', 'F', 'C'), 2}, [K_B0DC] = {KEY('B', '0', 'D', 'C'), 2},
    [K_B0AV] = {KEY('B', '0', 'A', 'V'), 2}, [K_B0AC] = {KEY('B', '0', 'A', 'C'), 2},
    [K_BUIC] = {KEY('B', 'U', 'I', 'C'), 1}, [K_B0CT] = {KEY('B', '0', 'C', 'T'), 2},
    [K_MSLD] = {KEY('M', 'S', 'L', 'D'), 1},
};

static struct {
    bool active;
    struct hv_vpower_conf conf;
    smc_dev_t *smc;
    u32 val[K_NUM];
    u32 valid;
    u32 seq;
    bool irq;
    u32 next, ticks;
    u8 fails[K_NUM]; /* a key missing on this firmware stops being polled after 3 failures */
} vp;

static struct {
    bool ready, pending, failed;
    u32 requested, applied, inflight;
} panel;

/* Keyboard backlight: fpwm0 (ADT arm-io/fpwm0, kbd-backlight@0), 24 MHz, 40 us period */
#define PWM_CTRL       0x00
#define PWM_OFF_CYCLES 0x18
#define PWM_ON_CYCLES  0x1c
#define PWM_PERIOD     960
static u64 kbdbl_base;
static u32 kbdbl_level;

static void kbdbl_set(u32 level)
{
    if (!kbdbl_base)
        return;
    kbdbl_level = level > 255 ? 255 : level;
    if (!kbdbl_level) {
        write32(kbdbl_base + PWM_CTRL, 0);
        return;
    }
    u32 on = kbdbl_level * PWM_PERIOD / 255;
    write32(kbdbl_base + PWM_ON_CYCLES, on);
    write32(kbdbl_base + PWM_OFF_CYCLES, PWM_PERIOD - on);
    write32(kbdbl_base + PWM_CTRL, BIT(0) | BIT(14) | BIT(5)); /* enable, output, update */
}

void hv_kbdbl_step(int dir)
{
    s32 l = (s32)kbdbl_level + dir * 32;
    kbdbl_set(l < 0 ? 0 : l);
}

static void set_irq(bool level)
{
    if (level != vp.irq) {
        vp.irq = level;
        hv_vgic_set_irq(vp.conf.intid, level);
    }
}

bool hv_panel_step(int dir)
{
    if (!panel.ready || panel.failed)
        return false;
    s32 level = (s32)panel.requested + dir * 5;
    panel.requested = level < 0 ? 0 : level > 100 ? 100 : level;
    return true;
}

bool hv_panel_ready(void)
{
    return panel.ready && !panel.failed;
}

static void panel_poll(void)
{
    if (!panel.ready || panel.failed)
        return;
    if (panel.pending) {
        int result;
        int ret = display_brightness_poll(&result);
        if (ret == 0)
            return;
        panel.pending = false;
        if (ret < 0 || result != 0) {
            panel.failed = true;
            printf("vPower: panel brightness failed; no retry until reboot\n");
            return;
        }
        panel.applied = panel.inflight;
        vp.seq++;
        set_irq(true);
        printf("vPower: panel brightness %u%% applied\n", panel.applied);
    } else if (display_idle_poll() < 0) {
        panel.failed = true;
        return;
    }
    if (panel.applied != panel.requested) {
        panel.inflight = panel.requested;
        if (display_brightness_start(2 + panel.inflight * 498 / 100) != 0) {
            panel.failed = true;
            return;
        }
        panel.pending = true;
    }
}

static void refresh_one(void)
{
    u32 k = vp.next;
    vp.next = (vp.next + 1) % K_NUM;
    if (vp.fails[k] >= 3)
        return;
    u32 v = 0;
    if (smc_read(vp.smc, keys[k].key, &v, keys[k].size) != keys[k].size) {
        vp.fails[k]++;
        return;
    }
    if (k == K_B0AC)
        v = (u32)(s32)(s16)v; /* signed current */
    bool changed = (vp.valid & BIT(k)) && v != vp.val[k];
    vp.val[k] = v;
    vp.valid |= BIT(k);
    /* AC and lid changes are events; battery values are polled by Windows (_BST) */
    if (changed && (k == K_CHIS || k == K_MSLD)) {
        vp.seq++;
        set_irq(true);
    }
}

static bool mmio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u32 off = addr - vp.conf.mmio_base;
    if (width != 2 || (off & 3)) {
        if (!write)
            *val = 0;
        return true;
    }
    if (write) {
        if (off == 0x30)
            set_irq(false);
        else if (off == 0x34)
            kbdbl_set(*val & 0xff);
        else if (off == 0x38 && *val <= 100 && panel.ready && !panel.failed)
            panel.requested = *val;
        return true;
    }
    switch (off) {
        case 0x00:
            *val = 0x5750354d; /* 'M5PW', little-endian */
            break;
        case 0x04:
            *val = vp.valid;
            break;
        case 0x08:
            *val = vp.val[K_CHIS] != 0;
            break;
        case 0x0c ... 0x24:
            *val = vp.val[K_B0RM + (off - 0x0c) / 4];
            break;
        case 0x28:
            *val = vp.val[K_MSLD] != 0;
            break;
        case 0x2c:
            *val = vp.seq;
            break;
        case 0x34:
            *val = kbdbl_level;
            break;
        case 0x38:
            *val = panel.requested;
            break;
        case 0x3c:
            *val = panel.applied;
            break;
        case 0x40:
            *val = panel.ready | (panel.pending << 1) | (panel.failed << 2);
            break;
        default:
            *val = 0;
    }
    return true;
}

int hv_map_vpower(const struct hv_vpower_conf *conf)
{
    if (vp.active || !conf || (conf->mmio_base & 0x3fff) || conf->intid < 32 || conf->intid > 1019)
        return -1;
    memset(&vp, 0, sizeof(vp));
    vp.conf = *conf;
    vp.smc = smc_shared();
    if (!vp.smc)
        return -1;
    for (int i = 0; i < K_NUM; i++)
        refresh_one();
    if (hv_map_hook(conf->mmio_base, mmio_hook, MMIO_SIZE) < 0)
        return -1;
    vp.active = true;
    memset(&panel, 0, sizeof(panel));
    /* Establish a known nonzero baseline before starting the guest. */
    if (display_set_brightness(201) == 0) {
        panel.ready = true;
        panel.requested = panel.applied = 40;
    }
    printf("vPower: panel brightness %s\n", panel.ready ? "ready at 40%" : "unavailable");
    int path[8];
    if (adt_path_offset_trace(adt, "/arm-io/fpwm0", path) >= 0 &&
        !adt_get_reg(adt, path, "reg", 0, &kbdbl_base, NULL) &&
        pmgr_adt_power_enable("/arm-io/fpwm0") >= 0) {
        kbdbl_set(0);
    } else {
        kbdbl_base = 0;
        printf("vPower: no keyboard backlight (fpwm0)\n");
    }
    printf("vPower: MMIO 0x%lx SPI %u: AC %u, %u/%u mAh, %u mV, %d mA, %u%%, lid %s (valid 0x%x)\n",
           conf->mmio_base, conf->intid, vp.val[K_CHIS] != 0, vp.val[K_B0RM], vp.val[K_B0FC],
           vp.val[K_B0AV], (s32)vp.val[K_B0AC], vp.val[K_BUIC], vp.val[K_MSLD] ? "closed" : "open",
           vp.valid);
    return 0;
}

void hv_vpower_poll(void)
{
    if (!vp.active)
        return;
    panel_poll();
    /* HV tick is ~1 kHz: one key every 25 ticks, the whole set ~4x per second */
    if (++vp.ticks % 25)
        return;
    refresh_one();
}
