# SPDX-License-Identifier: Apache-2.0
"""PIO as a JTAG controller (programs/jtag.pio), driving a modelled TAP.

Pins: TDI = uio[0], TMS = uio[1], TCK = uio[2], TDO = uio[3]. The MCU (JtagHost)
packs (TDI, TMS) pairs into FIFO words and reads TDO back. The TAP model follows
IEEE 1149.1: the 16-state controller, a 4-bit IR that captures ...01, IDCODE
selected after reset, BYPASS, and an 8-bit user data register.
"""

import random

import cocotb
from cocotb.triggers import FallingEdge

from pio_source import load
from test_uart_tx import ADDR_CTRL, ADDR_INSTR, reset_chip

HALF_PERIOD = 4
ADDR_FSTAT = 0x21
SM0 = 0x30
TXF, RXF, EXECCTRL, SHIFTCTRL, PINCTRL, START_PC, PINS_INIT, PINDIRS_INIT = 0, 1, 3, 4, 5, 6, 8, 9
FSTAT_SM0_RX_EMPTY, FSTAT_SM0_TX_FULL = 1 << 8, 1 << 16
PIN_TDI, PIN_TMS, PIN_TCK, PIN_TDO = 0, 1, 2, 3

PROGRAM = load("jtag.pio")["jtag"]
PINCTRL_JTAG = (1 << 29) | (2 << 20) | (PIN_TDO << 15) | (PIN_TCK << 10) | PIN_TDI
SHIFTCTRL_JTAG = (16 << 20) | (1 << 19) | (1 << 18) | (1 << 17) | (1 << 16)  # autopull 32, autopush 16

IR_IDCODE, IR_USER, IR_BYPASS = 0x1, 0x2, 0xF
IDCODE = 0x1234_5679  # bit 0 must be 1 (1149.1)

# TAP controller: next state for TMS = 0, TMS = 1
NEXT = {
    "TLR": ("RTI", "TLR"), "RTI": ("RTI", "SDS"),
    "SDS": ("CDR", "SIS"), "CDR": ("SDR", "E1D"), "SDR": ("SDR", "E1D"), "E1D": ("PDR", "UDR"),
    "PDR": ("PDR", "E2D"), "E2D": ("SDR", "UDR"), "UDR": ("RTI", "SDS"),
    "SIS": ("CIR", "TLR"), "CIR": ("SIR", "E1I"), "SIR": ("SIR", "E1I"), "E1I": ("PIR", "UIR"),
    "PIR": ("PIR", "E2I"), "E2I": ("SIR", "UIR"), "UIR": ("RTI", "SDS"),
}


class Tap:
    """A JTAG TAP on the pins. Also checks TDI/TMS are steady when TCK rises."""

    def __init__(self, dut):
        self.dut = dut
        self.state, self.ir, self.user = "TLR", IR_IDCODE, 0xA5
        self.shift, self.length, self.tdo = 0, 1, 1
        self.rises, self.setup_violations = [], 0
        cocotb.start_soon(self._run())

    def _dr_length(self):
        return {IR_IDCODE: 32, IR_USER: 8}.get(self.ir, 1)  # unknown instructions act as BYPASS

    def _rise(self, tms, tdi):
        state = self.state
        if state == "CDR":
            self.length = self._dr_length()
            self.shift = {IR_IDCODE: IDCODE, IR_USER: self.user}.get(self.ir, 0)
        elif state == "CIR":
            self.length, self.shift = 4, 0b0001
        elif state in ("SDR", "SIR"):
            self.shift = (self.shift >> 1) | (tdi << (self.length - 1))
        elif state == "UDR" and self.ir == IR_USER:
            self.user = self.shift
        elif state == "UIR":
            self.ir = self.shift
        elif state == "TLR":
            self.ir = IR_IDCODE
        self.state = NEXT[state][tms]

    async def _run(self):
        cycle, last_change, previous = 0, 0, (0, 0, 0)
        while True:
            await FallingEdge(self.dut.clk)
            cycle += 1
            out = self.dut.uio_out.value.to_unsigned()
            tck, tdi, tms = (out >> PIN_TCK) & 1, (out >> PIN_TDI) & 1, (out >> PIN_TMS) & 1
            if (tdi, tms) != previous[1:]:
                last_change = cycle
            if tck and not previous[0]:
                self.setup_violations += last_change == cycle
                self.rises.append(cycle)
                self._rise(tms, tdi)
            elif previous[0] and not tck:
                self.tdo = self.shift & 1 if self.state in ("SDR", "SIR") else 1
            self.dut.uio_in.value = self.tdo << PIN_TDO
            previous = (tck, tdi, tms)


class JtagHost:
    """The MCU side: (TMS, TDI) sequences in, TDO bits out."""

    def __init__(self, host):
        self.host = host

    async def clock(self, sequence):
        """Runs one TCK per (tms, tdi). Pads to 16 with TMS = 0: sequences end in Run-Test/Idle, which holds."""
        sequence = list(sequence) + [(0, 0)] * (-len(sequence) % 16)
        words = [sum((tdi << 2 * j) | (tms << 2 * j + 1) for j, (tms, tdi) in enumerate(sequence[i:i + 16]))
                 for i in range(0, len(sequence), 16)]
        sent, received = 0, []
        while len(received) < len(words):
            fstat = await self.host.read(ADDR_FSTAT)
            if sent < len(words) and not fstat & FSTAT_SM0_TX_FULL:
                await self.host.write(SM0 + TXF, words[sent])
                sent += 1
            elif not fstat & FSTAT_SM0_RX_EMPTY:
                received.append(await self.host.read(SM0 + RXF))
        return [(word >> (16 + j)) & 1 for word in received for j in range(16)]

    async def reset(self):
        await self.clock([(1, 0)] * 5 + [(0, 0)])  # Test-Logic-Reset, then Run-Test/Idle

    @staticmethod
    def _data(value, length):
        return [(int(i == length - 1), (value >> i) & 1) for i in range(length)]  # TMS 1 on the last bit

    async def shift_ir(self, value, length=4):
        tdo = await self.clock([(1, 0), (1, 0), (0, 0), (0, 0)] + self._data(value, length) + [(1, 0), (0, 0)])
        return sum(bit << i for i, bit in enumerate(tdo[4:4 + length]))

    async def shift_dr(self, value, length):
        tdo = await self.clock([(1, 0), (0, 0), (0, 0)] + self._data(value, length) + [(1, 0), (0, 0)])
        return sum(bit << i for i, bit in enumerate(tdo[3:3 + length]))


async def start(dut, start_clock=True):
    host = await reset_chip(dut, HALF_PERIOD, start_clock=start_clock)
    tap = Tap(dut)
    for offset, word in enumerate(PROGRAM["words"]):
        await host.write(ADDR_INSTR + offset, word)
    await host.write(SM0 + EXECCTRL, (PROGRAM["wrap"] << 12) | (PROGRAM["wrap_target"] << 7))
    await host.write(SM0 + SHIFTCTRL, SHIFTCTRL_JTAG)
    await host.write(SM0 + PINCTRL, PINCTRL_JTAG)
    await host.write(SM0 + PINS_INIT, 0)
    await host.write(SM0 + PINDIRS_INIT, (1 << PIN_TDI) | (1 << PIN_TMS) | (1 << PIN_TCK))
    await host.write(ADDR_CTRL, 0x1)
    return JtagHost(host), tap


@cocotb.test()
async def test_idcode_after_reset(dut):
    """After Test-Logic-Reset the DR is IDCODE. TDI/TMS never change on a TCK rise, and TCK runs at clk/5."""
    jtag, tap = await start(dut)
    await jtag.reset()
    assert tap.state == "RTI"
    assert await jtag.shift_dr(0, 32) == IDCODE
    assert tap.state == "RTI" and tap.setup_violations == 0
    gaps = {b - a for a, b in zip(tap.rises, tap.rises[1:])}
    assert min(gaps) == 5, f"TCK rise spacing {sorted(gaps)}"


@cocotb.test()
async def test_ir_capture_and_bypass(dut):
    """Shift-IR reads the ...01 capture pattern; BYPASS is a one-bit register (the data comes out one late)."""
    jtag, tap = await start(dut)
    await jtag.reset()
    assert await jtag.shift_ir(IR_BYPASS) == 0b0001
    assert tap.ir == IR_BYPASS
    pattern = random.getrandbits(40)
    assert await jtag.shift_dr(pattern, 41) == (pattern << 1) & ((1 << 41) - 1)  # BYPASS captures a 0


@cocotb.test()
async def test_user_register_write_then_read(dut):
    """Write the 8-bit user register through Update-DR, then read it back on the next scan."""
    jtag, tap = await start(dut)
    await jtag.reset()
    await jtag.shift_ir(IR_USER)
    assert await jtag.shift_dr(0x3C, 8) == 0xA5  # the old value comes out as the new one goes in
    assert tap.user == 0x3C
    assert await jtag.shift_dr(0x00, 8) == 0x3C
    await jtag.reset()
    assert tap.ir == IR_IDCODE, "Test-Logic-Reset didn't select IDCODE"
    assert await jtag.shift_dr(0, 32) == IDCODE
