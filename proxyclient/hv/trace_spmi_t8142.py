# SPDX-License-Identifier: GPL-2.0-or-later
# T8142: log all macOS accesses to the gen-4 SPMI controllers (IRQ register layout for the PD controllers).
from m1n1.trace import TraceMode

trace_device("/arm-io/nub-spmi-a0", TraceMode.SYNC)
trace_device("/arm-io/nub-spmi0", TraceMode.SYNC)
