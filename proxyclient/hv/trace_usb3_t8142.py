# SPDX-License-Identifier: GPL-2.0-or-later
# T8142: trace macOS's USB3 bring-up on port 0 (atc-phy0 + usb-drd0 control blocks).
# xHCI runtime (usb-drd0 reg[0] below +0xc000) and the 16 MiB axi2af window beyond 32 KiB are left out.
from m1n1.trace import TraceMode
from m1n1.utils import irange

S = TraceMode.SYNC
for name, addr, size in [
    ("atc0-core+lanes", 0x403000000, 0x58000),
    ("atc0-usb2phy",    0x402a90000, 0x4000),
    ("atc0-reg1",       0x402800000, 0x4000),
    ("atc0-axi2af",     0x400000000, 0x8000),
    ("drd0-glob+apple", 0x40228c000, 0x5800),
    ("drd0-reg1",       0x402200000, 0x4000),
    ("drd0-pipehandler",0x402a84000, 0x4000),
    ("drd0-reg5",       0x402a80000, 0x4000),
    ("drd0-reg6",       0x402080000, 0x4000),
    ("drd0-reg8",       0x402980000, 0x4000),
]:
    hv.trace_range(irange(addr, size), S, name=name)
