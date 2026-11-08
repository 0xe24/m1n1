/* SPDX-License-Identifier: MIT */
/* Standard PCI NVMe for edk2/Windows, backed by a host-selected ANS namespace-1 window.
 * Commands run synchronously under the HV's big lock. Private bounce buffers keep guest PRPs
 * away from the real controller. No format, discard, passthrough or namespace-management path.
 */
#include <malloc.h>
#include <string.h>

#include "hv.h"
#include "hv_vnvme.h"
#include "nvme.h"
#include "utils.h"

#define ECAM_SIZE         (1 << 20)
#define BAR_SIZE          0x4000
#define MAX_QID           8
#define MQES              255
#define PAGE              4096
#define MDTS              5
#define MAX_BYTES         (PAGE << MDTS)
#define PCI_MEM           BIT(1)
#define PCI_BM            BIT(2)
#define PCI_NOIRQ         BIT(10)
#define CC_EN             BIT(0)
#define CSTS_RDY          BIT(0)
#define CSTS_CFS          BIT(1)
#define SC_INVALID_OPCODE 0x01
#define SC_INVALID_FIELD  0x02
#define SC_DATA_XFER      0x04
#define SC_ABORTED        0x07
#define SC_INVALID_NS     0x0b
#define SC_CMD_SEQUENCE   0x0c
#define SC_WRITE_PROTECT  0x20
#define SC_LBA_RANGE      0x80
#define SC_CQ_INVALID     0x100
#define SC_QID_INVALID    0x101
#define SC_QSIZE_INVALID  0x102
#define SC_AER_LIMIT      0x105
#define SC_QDELETE        0x10c
#define DNR               0x4000

struct sqe {
    u8 opc, flags;
    u16 cid;
    u32 nsid;
    u64 reserved, mptr, prp1, prp2;
    u32 cdw10, cdw11, cdw12, cdw13, cdw14, cdw15;
};
struct cqe {
    u32 result, reserved;
    u16 sqhd, sqid, cid, status;
};
struct queue {
    bool valid;
    u64 base;
    u16 size, head, tail;
    u16 cqid;        /* SQ */
    u16 used;        /* CQ: entries not yet acknowledged */
    bool phase, ien; /* CQ */
};
_Static_assert(sizeof(struct sqe) == 64, "NVMe SQE size");
_Static_assert(sizeof(struct cqe) == 16, "NVMe CQE size");
_Static_assert(sizeof(struct hv_vnvme_conf) == 64, "proxy configuration layout");
static struct {
    bool active, failed, irq;
    struct hv_vnvme_conf conf;
    u16 pci_cmd;
    u8 int_line;
    u64 bar;
    bool probe_lo, probe_hi;
    u32 cc, csts, intms, aqa;
    u64 asq, acq;
    struct queue sq[MAX_QID + 1], cq[MAX_QID + 1];
    u32 features[12];
    bool aer[4];
    u16 aer_cid[4], aer_head[4];
    u8 *buffer;
    u64 *prplist;
    /* statistics (counter ticks): read from a paused HV via the raw ELF symbol `vn` */
    u64 st_cmds, st_backend, st_max_cmd, st_max_trap, st_tick_cmds;
    u32 poll_next;
    u64 st_sqdb, st_cqdb, st_cqdb_ignored, st_sqdb_empty;
} vn;

/* Commands run synchronously, so bound the time any one trap/tick spends on them: Storport
 * writes doorbells from DPCs, and a doorbell that drained a long queue (or waited behind other
 * CPUs doing so) exceeded Windows' 20 s single-DPC watchdog (0x133/0) during Setup. The rest of a
 * queue is processed from later doorbells and from the HV tick (hv_vnvme_poll). */
#define DOORBELL_BUDGET_US 500
#define TICK_BUDGET_US     300
static u64 vn_deadline(u32 us)
{
    return mrs(CNTPCT_EL0) + mrs(CNTFRQ_EL0) / 1000000 * us;
}

static bool range_in(u64 addr, u64 len, u64 base, u64 size)
{
    return len && addr >= base && len <= size && addr - base <= size - len;
}
static bool guest_mem(u64 addr, u64 len)
{
    if (!range_in(addr, len, vn.conf.ram_base, vn.conf.ram_size))
        return false;
    /* Check each 16 KiB stage-2 page too: carveouts and remapped/hooked pages are forbidden. */
    for (u64 p = addr & ~0x3fffUL; p < addr + len; p += 0x4000) {
        if (!hv_pt_is_ram(p) || (hv_pt_walk(p) & ~0x3fffUL) != p)
            return false;
    }
    return true;
}
struct prps {
    u64 addr[33];
    u32 len[33], count;
};
/* Snapshot/validate the entire chain before any copy or backend command. 128 KiB needs at most
 * 33 segments with a partial first page, so a chained PRP list is never needed. */
static bool get_prps(const struct sqe *cmd, u32 len, struct prps *prps)
{
    if (!len || len > MAX_BYTES || !cmd->prp1 || (cmd->prp1 & 3))
        return false;
    prps->count = 1;
    prps->addr[0] = cmd->prp1;
    prps->len[0] = min(len, PAGE - (u32)(cmd->prp1 & (PAGE - 1)));
    u32 left = len - prps->len[0];
    if (left) {
        u32 n = DIV_ROUND_UP(left, PAGE);
        if (!cmd->prp2 || (cmd->prp2 & (n == 1 ? PAGE - 1 : 7)))
            return false;
        if (n > 1 && ((cmd->prp2 & (PAGE - 1)) + n * 8 > PAGE || !guest_mem(cmd->prp2, n * 8)))
            return false;
        for (u32 i = 0; i < n; i++) {
            u64 p = cmd->prp2;
            if (n > 1)
                memcpy(&p, (void *)(cmd->prp2 + i * 8), 8);
            if (!p || (p & (PAGE - 1)))
                return false;
            u32 j = prps->count++;
            prps->addr[j] = p;
            prps->len[j] = min(left, PAGE);
            left -= prps->len[j];
        }
    }
    for (u32 i = 0; i < prps->count; i++)
        if (!guest_mem(prps->addr[i], prps->len[i]))
            return false;
    return true;
}
static void copy_prps(const struct prps *prps, bool to_guest)
{
    u32 off = 0;
    for (u32 i = 0; i < prps->count; i++) {
        void *guest = (void *)prps->addr[i];
        if (to_guest)
            memcpy(guest, vn.buffer + off, prps->len[i]);
        else
            memcpy(vn.buffer + off, guest, prps->len[i]);
        off += prps->len[i];
    }
}
static void update_irq(void)
{
    bool pending = false;
    for (u32 i = 0; i <= MAX_QID; i++)
        pending |= vn.cq[i].valid && vn.cq[i].ien && vn.cq[i].used;
    vn.irq = pending && !(vn.intms & 1) && !(vn.pci_cmd & PCI_NOIRQ) && (vn.pci_cmd & PCI_MEM);
    hv_vgic_set_irq(vn.conf.intid, vn.irq);
}
static void reset_controller(void)
{
    memset(vn.sq, 0, sizeof(vn.sq));
    memset(vn.cq, 0, sizeof(vn.cq));
    memset(vn.aer, 0, sizeof(vn.aer));
    memset(vn.features, 0, sizeof(vn.features));
    vn.features[7] = (MAX_QID - 1) | ((MAX_QID - 1) << 16);
    vn.features[4] = 0x157; /* temperature threshold (Kelvin) */
    vn.cc = vn.csts = vn.intms = 0;
    update_irq();
}
static bool complete(u16 sqid, u16 cid, u16 head, u32 result, u16 status)
{
    struct queue *cq = &vn.cq[vn.sq[sqid].cqid];
    if (!cq->valid || cq->used == cq->size ||
        !guest_mem(cq->base + cq->tail * sizeof(struct cqe), sizeof(struct cqe))) {
        vn.csts |= CSTS_CFS;
        return false;
    }
    struct cqe entry = {result, 0, head, sqid, cid, (status << 1) | cq->phase};
    /* Publish phase/status last so polling consumers see the completed data first. */
    u8 *dest = (void *)(cq->base + cq->tail * sizeof(entry));
    memcpy(dest, &entry, 14);
    dma_wmb();
    memcpy(dest + 14, &entry.status, 2);
    dma_wmb();
    if (++cq->tail == cq->size) {
        cq->tail = 0;
        cq->phase = !cq->phase;
    }
    cq->used++;
    return true;
}
static void put16(u32 off, u16 val)
{
    memcpy(vn.buffer + off, &val, 2);
}
static void put32(u32 off, u32 val)
{
    memcpy(vn.buffer + off, &val, 4);
}
static void put64(u32 off, u64 val)
{
    memcpy(vn.buffer + off, &val, 8);
}
static u16 identify(const struct sqe *cmd)
{
    struct prps prps;
    if (!get_prps(cmd, PAGE, &prps))
        return SC_DATA_XFER | DNR;
    memset(vn.buffer, 0, PAGE);
    switch (cmd->cdw10 & 0xff) {
        case 1:
            put16(0, 0x1b36);
            put16(2, 0x1b36);
            memset(vn.buffer + 4, ' ', 68);
            memcpy(vn.buffer + 4, "M5-WINDOWS-0001", 15);
            memcpy(vn.buffer + 24, "m1n1 partition NVMe", 19);
            memcpy(vn.buffer + 64, "0.1", 3);
            vn.buffer[77] = MDTS;
            put32(80, 0x00010300);
            vn.buffer[258] = 3;    /* ACL: four aborts */
            vn.buffer[259] = 3;    /* AERL: four outstanding requests */
            vn.buffer[261] = 3;    /* one firmware slot, slot 1 read only */
            vn.buffer[512] = 0x66; /* SQES: 64 */
            vn.buffer[513] = 0x44; /* CQES: 16 */
            put32(516, 1);         /* NN */
            /* VWC=1: writes complete without a backend flush; the guest's NVMe Flush is passed
             * to ANS. A flush per write made each trapped doorbell slow enough that Storport's
             * submission DPC exceeded Windows' DPC watchdog (0x133/0) during Setup. */
            vn.buffer[525] = 1;
            put16(2048, 250); /* power state 0 maximum: 2.50 W */
            break;
        case 0:
            if (cmd->nsid != 1)
                return SC_INVALID_NS | DNR;
            put64(0, vn.conf.lba_count);
            put64(8, vn.conf.lba_count);
            put64(16, vn.conf.lba_count);
            vn.buffer[130] = 12; /* LBAF0: 4 KiB, no metadata */
            break;
        case 2: /* active namespace list (NSID is exclusive starting ID) */
            if (cmd->nsid < 1)
                put32(0, 1);
            break;
        case 3: /* namespace descriptor list: no global identifier advertised */
            if (cmd->nsid != 1)
                return SC_INVALID_NS | DNR;
            break;
        default:
            return SC_INVALID_FIELD | DNR;
    }
    copy_prps(&prps, true);
    return 0;
}
static u16 get_log(const struct sqe *cmd)
{
    u32 numd = (cmd->cdw10 >> 16) | ((cmd->cdw11 & 0xffff) << 16);
    if (numd >= MAX_BYTES / 4)
        return SC_INVALID_FIELD | DNR;
    u32 len = (numd + 1) * 4;
    u64 offset = (u64)cmd->cdw12 | ((u64)cmd->cdw13 << 32);
    struct prps prps;
    if ((offset & 3) || !get_prps(cmd, len, &prps))
        return SC_INVALID_FIELD | DNR;
    memset(vn.buffer, 0, len);
    switch (cmd->cdw10 & 0xff) {
        case 1:
            break; /* synthetic error log (no records) */
        case 2:
            if (offset == 0) {
                vn.buffer[1] = 0x2c;
                vn.buffer[2] = 1; /* 300 Kelvin */
                vn.buffer[3] = 100;
                vn.buffer[4] = 10; /* spare, threshold */
            }
            break;
        case 3:
            if (offset == 0) {
                vn.buffer[0] = 1;
                if (len >= 16)
                    memcpy(vn.buffer + 8, "0.1     ", 8);
            }
            break;
        default:
            return SC_INVALID_FIELD | DNR;
    }
    copy_prps(&prps, true);
    return 0;
}
/* AERs remain outstanding until reset or Abort; no asynchronous events are generated. */
static u16 admin(const struct sqe *cmd, u32 *result, bool *deferred)
{
    u16 qid = cmd->cdw10;
    u32 size = (cmd->cdw10 >> 16) + 1;
    struct queue *q;
    switch (cmd->opc) {
        case 0x06:
            return identify(cmd);
        case 0x02:
            return get_log(cmd);
        case 0x05: /* create CQ */
        case 0x01: /* create SQ */
            if (!qid || qid > MAX_QID)
                return SC_QID_INVALID | DNR;
            q = cmd->opc == 5 ? &vn.cq[qid] : &vn.sq[qid];
            if (q->valid)
                return SC_QID_INVALID | DNR;
            if (size < 2 || size > MQES + 1)
                return SC_QSIZE_INVALID | DNR;
            if (!(cmd->cdw11 & 1) || (cmd->prp1 & (PAGE - 1)) ||
                !guest_mem(cmd->prp1, size * (cmd->opc == 5 ? 16 : 64)))
                return SC_INVALID_FIELD | DNR;
            if (cmd->opc == 5) {
                if (cmd->cdw11 >> 16) /* only INTx vector 0 */
                    return SC_INVALID_FIELD | DNR;
                *q = (struct queue){.valid = true,
                                    .base = cmd->prp1,
                                    .size = size,
                                    .phase = true,
                                    .ien = !!(cmd->cdw11 & 2)};
            } else {
                u16 cqid = cmd->cdw11 >> 16;
                if (!cqid || cqid > MAX_QID || !vn.cq[cqid].valid)
                    return SC_CQ_INVALID | DNR;
                *q = (struct queue){.valid = true, .base = cmd->prp1, .size = size, .cqid = cqid};
            }
            return 0;
        case 0x00: /* delete SQ */
        case 0x04: /* delete CQ */
            if (!qid || qid > MAX_QID)
                return SC_QID_INVALID | DNR;
            q = cmd->opc == 4 ? &vn.cq[qid] : &vn.sq[qid];
            if (!q->valid)
                return SC_QID_INVALID | DNR;
            if (cmd->opc == 4) {
                for (u32 i = 1; i <= MAX_QID; i++)
                    if (vn.sq[i].valid && vn.sq[i].cqid == qid)
                        return SC_QDELETE | DNR;
            }
            memset(q, 0, sizeof(*q));
            return 0;
        case 0x09:
        case 0x0a: {
            u32 fid = cmd->cdw10 & 0xff;
            if (!fid || fid > 11 || fid == 3)
                return SC_INVALID_FIELD | DNR;
            if (cmd->opc == 9) {
                if (cmd->cdw10 & BIT(31)) /* not saveable */
                    return SC_INVALID_FIELD | DNR;
                if (fid == 7) {
                    for (u32 i = 1; i <= MAX_QID; i++)
                        if (vn.sq[i].valid || vn.cq[i].valid)
                            return SC_CMD_SEQUENCE | DNR;
                    if ((u16)cmd->cdw11 == 0xffff || cmd->cdw11 >> 16 == 0xffff)
                        return SC_INVALID_FIELD | DNR;
                    vn.features[fid] = min(cmd->cdw11 & 0xffff, MAX_QID - 1) |
                                       (min(cmd->cdw11 >> 16, MAX_QID - 1) << 16);
                } else if (fid == 2 || fid == 6) {
                    if (cmd->cdw11) /* single power state, no volatile write cache */
                        return SC_INVALID_FIELD | DNR;
                } else if (fid == 9) {
                    if (cmd->cdw11 & 0xffff)
                        return SC_INVALID_FIELD | DNR;
                    vn.features[fid] = cmd->cdw11;
                } else {
                    vn.features[fid] = cmd->cdw11;
                }
            } else if (cmd->cdw10 & 0x700) {
                return SC_INVALID_FIELD | DNR; /* current value only */
            }
            *result = vn.features[fid];
            return 0;
        }
        case 0x0c:
            for (u32 i = 0; i < ARRAY_SIZE(vn.aer); i++) {
                if (vn.aer[i])
                    continue;
                vn.aer[i] = true;
                vn.aer_cid[i] = cmd->cid;
                vn.aer_head[i] = vn.sq[0].head;
                *deferred = true;
                return 0;
            }
            return SC_AER_LIMIT | DNR;
        case 0x08:
            *result = 1; /* command not found */
            if ((cmd->cdw10 & 0xffff) == 0) {
                for (u32 i = 0; i < ARRAY_SIZE(vn.aer); i++) {
                    if (!vn.aer[i] || vn.aer_cid[i] != cmd->cdw10 >> 16)
                        continue;
                    if (vn.cq[0].used + 2 > vn.cq[0].size)
                        return SC_CMD_SEQUENCE; /* reserve Abort completion slot */
                    complete(0, vn.aer_cid[i], vn.aer_head[i], 0, SC_ABORTED);
                    vn.aer[i] = false;
                    *result = 0;
                    break;
                }
            }
            return 0;
        default:
            return SC_INVALID_OPCODE | DNR;
    }
}
static u16 io_command(const struct sqe *cmd)
{
    if (cmd->nsid != 1 && !(cmd->opc == 0 && cmd->nsid == 0xffffffff))
        return SC_INVALID_NS | DNR;
    if (cmd->opc != 0 && cmd->opc != 1 && cmd->opc != 2)
        return SC_INVALID_OPCODE | DNR;
    bool write = cmd->opc == 1;
    bool discard = write && !(vn.conf.flags & VNVME_ALLOW_WRITE);
    if (discard && !(vn.conf.flags & VNVME_DISCARD_WRITE))
        return SC_WRITE_PROTECT | DNR;
    if (vn.failed)
        return SC_DATA_XFER | DNR;
    if (cmd->opc == 0) {
        if (!(vn.conf.flags & VNVME_ALLOW_WRITE) || nvme_flush(1))
            return 0;
        vn.failed = true;
        vn.csts |= CSTS_CFS;
        return SC_DATA_XFER | DNR;
    }
    u64 lba = (u64)cmd->cdw10 | ((u64)cmd->cdw11 << 32);
    u32 count = (cmd->cdw12 & 0xffff) + 1;
    if (lba >= vn.conf.lba_count || count > vn.conf.lba_count - lba)
        return SC_LBA_RANGE | DNR;
    if (count > MAX_BYTES / PAGE || cmd->mptr || (cmd->cdw12 & 0x3fff0000))
        return SC_INVALID_FIELD | DNR;
    struct prps prps;
    if (!get_prps(cmd, count * PAGE, &prps))
        return SC_DATA_XFER | DNR;
    if (discard)
        return 0;
    if (write)
        copy_prps(&prps, false);
    u64 prp2 = count == 1 ? 0 : count == 2 ? (u64)vn.buffer + PAGE : (u64)vn.prplist;
    u64 t0 = mrs(CNTPCT_EL0);
    int status = nvme_rw(1, write, vn.conf.lba_base + lba, count, (u64)vn.buffer, prp2);
    u64 dt = mrs(CNTPCT_EL0) - t0;
    vn.st_cmds++;
    vn.st_backend += dt;
    vn.st_max_cmd = max(vn.st_max_cmd, dt);
    if (status < 0) {
        /* A lost backend completion must not be retried with the same ANS tag. */
        vn.failed = true;
        vn.csts |= CSTS_CFS;
        return SC_DATA_XFER | DNR;
    }
    if (status)
        return status;
    if (!write) {
        copy_prps(&prps, true);
    }
    return 0;
}
static void process_sq(u32 qid, u64 deadline)
{
    struct queue *sq = &vn.sq[qid];
    if (!sq->valid || !(vn.csts & CSTS_RDY) || (vn.csts & (CSTS_CFS | 0xc)) ||
        !(vn.pci_cmd & PCI_BM))
        return;
    struct queue *cq = &vn.cq[sq->cqid];
    bool first = true;
    while (sq->head != sq->tail && cq->used < cq->size &&
           (first || mrs(CNTPCT_EL0) < deadline)) {
        first = false;
        struct sqe cmd;
        u64 addr = sq->base + sq->head * sizeof(cmd);
        if (!guest_mem(addr, sizeof(cmd))) {
            vn.csts |= CSTS_CFS;
            break;
        }
        dma_rmb();
        memcpy(&cmd, (void *)addr, sizeof(cmd));
        sq->head = (sq->head + 1) % sq->size;
        u32 result = 0;
        bool deferred = false;
        u16 status;
        if (cmd.flags || cmd.mptr) /* no fused commands, SGLs or metadata */
            status = SC_INVALID_FIELD | DNR;
        else
            status = qid ? io_command(&cmd) : admin(&cmd, &result, &deferred);
        if (!deferred && !complete(qid, cmd.cid, sq->head, result, status))
            break;
        if (vn.csts & CSTS_CFS)
            break;
    }
    update_irq();
}
static void set_cc(u32 cc)
{
    if (!(cc & CC_EN)) {
        reset_controller();
        vn.cc = cc;
        return;
    }
    if (!(vn.cc & CC_EN)) {
        u32 sqsize = (vn.aqa & 0xfff) + 1, cqsize = ((vn.aqa >> 16) & 0xfff) + 1;
        /* CSS=NVM, MPS=4KiB, round-robin arbitration, SQE=64, CQE=16. */
        if (vn.failed || (cc & ~0x00ff0001U) || ((cc >> 16) & 0xf) != 6 ||
            ((cc >> 20) & 0xf) != 4 || (vn.aqa & 0xf000f000) || sqsize < 2 || sqsize > MQES + 1 ||
            cqsize < 2 || cqsize > MQES + 1 || (vn.asq & (PAGE - 1)) || (vn.acq & (PAGE - 1)) ||
            !guest_mem(vn.asq, sqsize * 64) || !guest_mem(vn.acq, cqsize * 16)) {
            vn.csts = CSTS_CFS;
        } else {
            vn.sq[0] = (struct queue){.valid = true, .base = vn.asq, .size = sqsize};
            vn.cq[0] = (struct queue){
                .valid = true, .base = vn.acq, .size = cqsize, .phase = true, .ien = true};
            vn.csts = CSTS_RDY;
        }
    }
    vn.cc = cc;
    if ((cc >> 14) & 3)
        vn.csts = (vn.csts & ~0xcU) | 8; /* synchronous commands: shutdown done */
    else
        vn.csts &= ~0xcU;
}
static bool mmio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    if (width < 0 || width > 3)
        return false;
    u32 bytes = 1U << width;
    if (!vn.active || !(vn.pci_cmd & PCI_MEM) || !range_in(addr, bytes, vn.bar, BAR_SIZE)) {
        if (!write)
            *val = ~0UL;
        return true;
    }
    u32 off = addr - vn.bar;
    if (off >= 0x1000) {
        u32 db = (off - 0x1000) / 4, qid = db / 2;
        if (!write) {
            *val = 0;
            return true;
        }
        if (width != 2 || (off & 3) || qid > MAX_QID || (*val >> 16))
            return true;
        struct queue *q = db & 1 ? &vn.cq[qid] : &vn.sq[qid];
        if (!q->valid || *val >= q->size)
            return true;
        if (!(db & 1)) {
            vn.st_sqdb++;
            if (q->tail == *val)
                vn.st_sqdb_empty++;
            q->tail = *val;
            u64 t0 = mrs(CNTPCT_EL0);
            process_sq(qid, vn_deadline(DOORBELL_BUDGET_US));
            vn.st_max_trap = max(vn.st_max_trap, mrs(CNTPCT_EL0) - t0);
        } else {
            vn.st_cqdb++;
            u32 consumed = (*val + q->size - q->head) % q->size;
            if (!consumed && q->used == q->size)
                consumed = q->size; /* full traversal of completely full CQ */
            if (consumed > q->used) {
                vn.st_cqdb_ignored++;
                return true;
            }
            q->head = *val;
            q->used -= consumed;
            u64 deadline = vn_deadline(DOORBELL_BUDGET_US);
            for (u32 i = 0; i <= MAX_QID; i++)
                if (vn.sq[i].valid && vn.sq[i].cqid == qid)
                    process_sq(i, deadline);
            update_irq();
        }
        return true;
    }
    if ((off & (bytes - 1)) || width < 2)
        return false;
    u64 value = 0;
    switch (off) {
        case 0:
            value = MQES | BIT(16) | (1UL << 24) | BIT(37);
            break;
        case 4:
            value = BIT(5);
            break; /* upper CAP */
        case 8:
            value = 0x00010300;
            break;
        case 0xc:
        case 0x10:
            value = vn.intms;
            break;
        case 0x14:
            value = vn.cc;
            break;
        case 0x1c:
            value = vn.csts;
            break;
        case 0x24:
            value = vn.aqa;
            break;
        case 0x28:
            value = vn.asq;
            break;
        case 0x2c:
            value = vn.asq >> 32;
            break;
        case 0x30:
            value = vn.acq;
            break;
        case 0x34:
            value = vn.acq >> 32;
            break;
    }
    if (!write) {
        *val = width == 2 ? (u32)value : value;
        return true;
    }
    if (width == 3 && off != 0x28 && off != 0x30)
        return false;
    switch (off) {
        case 0xc:
            vn.intms |= *val;
            update_irq();
            break;
        case 0x10:
            vn.intms &= ~*val;
            update_irq();
            break;
        case 0x14:
            set_cc(*val);
            break;
        case 0x24:
            if (!(vn.cc & CC_EN))
                vn.aqa = *val;
            break;
        case 0x28:
            if (!(vn.cc & CC_EN))
                vn.asq = width == 3 ? *val : (vn.asq & 0xffffffff00000000UL) | (u32)*val;
            break;
        case 0x2c:
            if (!(vn.cc & CC_EN))
                vn.asq = (vn.asq & 0xffffffff) | (*val << 32);
            break;
        case 0x30:
            if (!(vn.cc & CC_EN))
                vn.acq = width == 3 ? *val : (vn.acq & 0xffffffff00000000UL) | (u32)*val;
            break;
        case 0x34:
            if (!(vn.cc & CC_EN))
                vn.acq = (vn.acq & 0xffffffff) | (*val << 32);
            break;
    }
    return true;
}
static bool ecam_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    if (width < 0 || width > 2)
        return false;
    u32 off = addr - vn.conf.ecam, bytes = 1U << width;
    if (!vn.active || off >= 0x1000) {
        if (!write)
            *val = ~0UL;
        return true;
    }
    if ((off & (bytes - 1)) || (off & 3) + bytes > 4)
        return false;
    u32 reg = off & ~3U, value = 0;
    switch (reg) {
        case 0:
            value = 0x00101b36;
            break;
        case 4:
            value = vn.pci_cmd | (vn.irq ? BIT(19) : 0);
            break;
        case 8:
            value = 0x01080201;
            break;
        case 0x10:
            value = vn.probe_lo ? (~(BAR_SIZE - 1U) | 4) : (u32)vn.bar | 4;
            break;
        case 0x14:
            value = vn.probe_hi ? 0xffffffff : vn.bar >> 32;
            break;
        case 0x2c:
            value = 0x00101b36;
            break;
        case 0x3c:
            value = vn.int_line | 0x100;
            break; /* INTx A, no MSI */
    }
    u32 shift = (off & 3) * 8, mask = bytes == 4 ? 0xffffffff : (1U << (bytes * 8)) - 1;
    if (!write) {
        *val = (value >> shift) & mask;
        return true;
    }
    value = (value & ~(mask << shift)) | (((u32)*val & mask) << shift);
    switch (reg) {
        case 4:
            vn.pci_cmd = value & (PCI_MEM | PCI_BM | PCI_NOIRQ);
            update_irq();
            break;
        case 0x10:
            vn.probe_lo = value == 0xffffffff;
            if (!vn.probe_lo)
                vn.bar = (vn.bar & 0xffffffff00000000UL) | (value & ~(BAR_SIZE - 1U));
            break;
        case 0x14:
            vn.probe_hi = value == 0xffffffff;
            if (!vn.probe_hi)
                vn.bar = (vn.bar & 0xffffffff) | ((u64)value << 32);
            break;
        case 0x3c:
            vn.int_line = value;
            break;
    }
    /* Entire aperture is trapped once; BAR moves cannot leave stale MMIO mappings. */
    return true;
}
int hv_map_vnvme(const struct hv_vnvme_conf *conf)
{
    if (vn.active || !hv_vgic_enabled || !nvme_is_initialized() ||
        (conf->flags & ~(VNVME_ALLOW_WRITE | VNVME_DISCARD_WRITE)) || conf->intid < 32 || conf->intid > 1019 ||
        !conf->lba_count || conf->lba_base > ~0UL - conf->lba_count || !conf->ram_size ||
        conf->ram_base > ~0UL - conf->ram_size || ((conf->ram_base | conf->ram_size) & 0x3fff) ||
        (conf->ecam & (ECAM_SIZE - 1)) || conf->ecam > 0x100000000UL - ECAM_SIZE ||
        ((conf->mmio_base | conf->mmio_size) & (BAR_SIZE - 1)) || conf->mmio_size < BAR_SIZE ||
        conf->mmio_size > (1 << 24) || conf->mmio_base > 0x100000000UL - conf->mmio_size ||
        !(conf->ecam + ECAM_SIZE <= conf->mmio_base ||
          conf->mmio_base + conf->mmio_size <= conf->ecam) ||
        !(conf->ram_base + conf->ram_size <= conf->ecam ||
          conf->ecam + ECAM_SIZE <= conf->ram_base) ||
        !(conf->ram_base + conf->ram_size <= conf->mmio_base ||
          conf->mmio_base + conf->mmio_size <= conf->ram_base))
        return -1;
    memset(&vn, 0, sizeof(vn));
    vn.conf = *conf;
    vn.buffer = memalign(0x4000, MAX_BYTES);
    vn.prplist = memalign(0x4000, PAGE);
    if (!vn.buffer || !vn.prplist) {
        free(vn.buffer);
        free(vn.prplist);
        return -1;
    }
    for (u32 i = 0; i < MAX_BYTES / PAGE - 1; i++)
        vn.prplist[i] = (u64)vn.buffer + (i + 1) * PAGE;
    vn.bar = conf->mmio_base;
    reset_controller();
    if (hv_map_hook(conf->ecam, ecam_hook, ECAM_SIZE) < 0)
        goto fail;
    if (hv_map_hook(conf->mmio_base, mmio_hook, conf->mmio_size) < 0) {
        hv_unmap(conf->ecam, ECAM_SIZE);
        goto fail;
    }
    vn.active = true;
    printf("vNVMe: ECAM 0x%lx, MMIO 0x%lx, SPI %u, ANS LBA %lu + %lu (%s)\n", conf->ecam,
           conf->mmio_base, conf->intid, conf->lba_base, conf->lba_count,
           conf->flags & VNVME_ALLOW_WRITE    ? "writable"
           : conf->flags & VNVME_DISCARD_WRITE ? "writes discarded"
                                               : "read only");
    return 0;
fail:
    free(vn.buffer);
    free(vn.prplist);
    return -1;
}

void hv_vnvme_shutdown(void)
{
    if (!vn.active)
        return;
    /* Stop submissions and withdraw INTx before releasing ANS queues and DMA buffers. */
    vn.active = false;
    vn.pci_cmd = 0;
    reset_controller();
    nvme_shutdown();
    free(vn.buffer);
    free(vn.prplist);
    vn.buffer = NULL;
    vn.prplist = NULL;
}

/* HV tick (boot CPU, under the HV lock): continue queues left over by budgeted doorbells. */
void hv_vnvme_poll(void)
{
    if (!vn.active)
        return;
    if (vn.irq)
        hv_vgic_retrigger(vn.conf.intid);
    u64 deadline = vn_deadline(TICK_BUDGET_US);
    bool did = false;
    for (u32 i = 0; i <= MAX_QID; i++) {
        if (did && mrs(CNTPCT_EL0) >= deadline)
            break;
        u32 qid = (vn.poll_next + i) % (MAX_QID + 1);
        struct queue *sq = &vn.sq[qid];
        if (sq->valid && sq->head != sq->tail) {
            did = true;
            u64 before = vn.st_cmds;
            process_sq(qid, deadline);
            vn.st_tick_cmds += vn.st_cmds - before;
            vn.poll_next = qid + 1;
        }
    }
}
