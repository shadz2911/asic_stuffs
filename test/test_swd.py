# SPDX-License-Identifier: Apache-2.0
"""PIO as an SWD host (programs/swd.pio), driving a modelled SW-DP.

Pins: SWCLK = uio[0], SWDIO = uio[1]. The MCU (SwdHost) builds the packets from
bit-level read/write commands and makes every decision: ACK handling, retries
on WAIT, parity. The target model follows ADIv5 (ARM IHI 0031) for SWD v1:
the JTAG-to-SWD switch, line reset, the 8-bit request, turnaround, the 3-bit
ACK, even parity, posted AP reads through RDBUFF, WAIT from a slow AP, and the
sticky WDATAERR that FAULTs AP accesses until ABORT clears it. It also checks
nobody fights over SWDIO and that the host never changes SWDIO on a rise.
"""

import random

import cocotb
from cocotb.triggers import FallingEdge

from pio_source import load
from test_uart_tx import ADDR_CTRL, ADDR_INSTR, reset_chip

HALF_PERIOD = 4
ADDR_FSTAT = 0x21
SM0 = 0x30
TXF, RXF, EXECCTRL, SHIFTCTRL, PINCTRL, PINS_INIT, PINDIRS_INIT = 0, 1, 3, 4, 5, 8, 9
FSTAT_SM0_RX_EMPTY, FSTAT_SM0_TX_FULL = 1 << 8, 1 << 16
PIN_SWCLK, PIN_SWDIO = 0, 1

PROGRAM = load("swd.pio")["swd"]
PINCTRL_SWD = ((1 << 29) | (1 << 26) | (1 << 20) | (PIN_SWDIO << 15) | (PIN_SWCLK << 10)
               | (PIN_SWDIO << 5) | PIN_SWDIO)
SHIFTCTRL_SWD = (1 << 19) | (1 << 18)  # both shift right, no autopull or autopush

ACK_OK, ACK_WAIT, ACK_FAULT, ACK_NONE = 0b001, 0b010, 0b100, 0b111  # NONE: nobody drove, the pull-up reads 1s
DP, AP = 0, 1
DPIDR = 0x2BA0_1477
DP_DPIDR, DP_ABORT, DP_CTRL_STAT, DP_SELECT, DP_RDBUFF = 0x0, 0x0, 0x4, 0x8, 0xC
ABORT_WDERRCLR = 1 << 3
CTRL_STAT_WDATAERR = 1 << 7
JTAG_TO_SWD = 0xE79E


def parity(value):
    return bin(value).count("1") & 1


class SwdTarget:
    """A SW-DP with one AP: 16 plain registers, banked by SELECT.APBANKSEL."""

    def __init__(self, dut, ap_waits=0, output_delay=2):
        self.dut = dut
        self.ap_waits = ap_waits  # answer WAIT to this many AP accesses first
        self.output_delay = output_delay  # clk cycles from a SWCLK rise to SWDIO changing (40 ns at 50 MHz)
        self.cycle, self.pending = 0, None
        self.mode, self.state = "jtag", "lockout"  # until the switch sequence and a line reset
        self.history, self.ones = [], 0
        self.drive = None  # the bit the target drives on SWDIO, or None
        self.queue = []  # what to do on the coming rises
        self.select = self.ctrl_stat = self.rdbuff = 0
        self.ap = {}
        self.acks, self.contention, self.setup_violations, self.rises = [], 0, 0, []
        cocotb.start_soon(self._run())

    def _line(self):
        oe = (self.dut.uio_oe.value.to_unsigned() >> PIN_SWDIO) & 1
        if oe and self.drive is not None:
            self.contention += 1
        if oe:
            return (self.dut.uio_out.value.to_unsigned() >> PIN_SWDIO) & 1
        return 1 if self.drive is None else self.drive  # pull-up

    def _access(self, ap, read, addr):
        """-> (ack, read data). Writes are done in _write_data once the data arrives."""
        if self.ctrl_stat & CTRL_STAT_WDATAERR and (ap or (read, addr) == (False, DP_SELECT) or
                                                    (read, addr) == (True, DP_RDBUFF)):
            return ACK_FAULT, 0
        if ap and self.ap_waits:
            self.ap_waits -= 1
            return ACK_WAIT, 0
        if not read:
            return ACK_OK, 0
        if ap:  # posted: this read returns the last one's result
            value, self.rdbuff = self.rdbuff, self.ap.get(self._ap_index(addr), 0)
            return ACK_OK, value
        return ACK_OK, {DP_DPIDR: DPIDR, DP_CTRL_STAT: self.ctrl_stat, DP_RDBUFF: self.rdbuff}.get(addr, 0)

    def _ap_index(self, addr):
        return (self.select & 0xF0) | addr

    def _write_data(self, value, bit_parity):
        ap, addr = self.request
        if bit_parity != parity(value):
            self.ctrl_stat |= CTRL_STAT_WDATAERR
        elif ap:
            self.ap[self._ap_index(addr)] = value
        elif addr == DP_ABORT and value & ABORT_WDERRCLR:
            self.ctrl_stat &= ~CTRL_STAT_WDATAERR
        elif addr == DP_CTRL_STAT:
            self.ctrl_stat = value & ~CTRL_STAT_WDATAERR
        elif addr == DP_SELECT:
            self.select = value

    def _request(self, bits):
        start, apndp, rnw, a2, a3, par, stop, park = bits
        if not (start and not stop and park and par == apndp ^ rnw ^ a2 ^ a3):
            self.state = "lockout"  # no reply; a line reset recovers
            return
        addr = (a3 << 3) | (a2 << 2)
        ack, value = self._access(apndp, rnw, addr)
        self.acks.append(ack)
        self.queue = [("drive", (ack >> i) & 1) for i in range(3)]
        if ack == ACK_OK and rnw:
            self.queue += [("drive", (value >> i) & 1) for i in range(32)] + [("drive", parity(value))]
        self.queue += [("release", None), ("skip", None)]  # the turnaround
        if ack == ACK_OK and not rnw:
            self.request, self.data = (apndp, addr), []
            self.queue.append(("write", None))
        self.state = "busy"

    def _rise(self, bit):
        if self.state in ("idle", "request", "write", "lockout", "reset"):
            self.ones = self.ones + 1 if bit else 0
            self.history = (self.history + [bit])[-66:]
        if self.mode == "jtag":
            tail = sum(b << i for i, b in enumerate(self.history[-16:]))
            if tail == JTAG_TO_SWD and self.history[:-16][-50:] == [1] * 50:
                self.mode, self.state = "swd", "lockout"
            return
        if self.state != "busy" and self.ones >= 50:
            self.state = "reset"
            return
        if self.state == "reset":
            self.state = "idle" if bit == 0 else "reset"
        elif self.state == "idle" and bit:
            self.state, self.bits = "request", [1]
        elif self.state == "request":
            self.bits.append(bit)
            if len(self.bits) == 8:
                self._request(self.bits)
        elif self.state == "write":
            self.data.append(bit)
            if len(self.data) == 33:
                self._write_data(sum(b << i for i, b in enumerate(self.data[:32])), self.data[32])
                self.state = "idle"
        elif self.state == "busy":
            action, value = self.queue.pop(0)
            if action in ("drive", "release"):
                self.pending = (self.cycle + self.output_delay, value)
            elif action == "write":
                self.state = "write"
                self._rise(bit)
            if action == "skip" and not self.queue:
                self.state = "idle"

    async def _run(self):
        previous_clk, previous_io = 0, 1
        while True:
            await FallingEdge(self.dut.clk)
            self.cycle += 1
            if self.pending and self.cycle >= self.pending[0]:
                self.drive, self.pending = self.pending[1], None
            clk = (self.dut.uio_out.value.to_unsigned() >> PIN_SWCLK) & 1
            io = self._line()
            if clk and not previous_clk:
                self.rises.append(self.cycle)
                self.setup_violations += io != previous_io and self.drive is None
                self._rise(io)
            self.dut.uio_in.value = self._line() << PIN_SWDIO
            previous_clk, previous_io = clk, io


class SwdHost:
    """The MCU side: bit-level commands to the PIO, packets and retries on top."""

    def __init__(self, host):
        self.host = host

    async def _push(self, word):
        while (await self.host.read(ADDR_FSTAT)) & FSTAT_SM0_TX_FULL:
            pass
        await self.host.write(SM0 + TXF, word)

    async def write_bits(self, value, count):
        for start in range(0, count, 32):
            n = min(32, count - start)
            await self._push((1 << 5) | (n - 1))
            await self._push((value >> start) & 0xFFFF_FFFF)

    async def read_bits(self, count):
        await self._push(count - 1)
        while (await self.host.read(ADDR_FSTAT)) & FSTAT_SM0_RX_EMPTY:
            pass
        return (await self.host.read(SM0 + RXF)) >> (32 - count)

    async def line_reset(self):
        await self.write_bits((1 << 64) - 1, 64)
        await self.write_bits(0, 8)  # idle cycles

    async def jtag_to_swd(self):
        await self.write_bits((1 << 64) - 1, 64)
        await self.write_bits(JTAG_TO_SWD, 16)
        await self.line_reset()

    async def transfer(self, ap, read, addr, data=0, request_parity_error=False, data_parity_error=False):
        """One packet. -> (ack, read data or None)."""
        a2, a3 = (addr >> 2) & 1, (addr >> 3) & 1
        par = ap ^ read ^ a2 ^ a3 ^ request_parity_error
        await self.write_bits(1 | (ap << 1) | (read << 2) | (a2 << 3) | (a3 << 4) | (par << 5) | (1 << 7), 8)
        if read:
            ack = (await self.read_bits(4)) >> 1  # turnaround, then the ACK
            if ack != ACK_OK:
                await self.read_bits(1)  # turnaround back to the host
                return ack, None
            value = await self.read_bits(32)
            tail = await self.read_bits(2)  # parity, turnaround
            assert tail & 1 == parity(value), "read data parity"
            return ack, value
        ack = ((await self.read_bits(5)) >> 1) & 0b111  # turnaround, ACK, turnaround
        if ack == ACK_OK:
            await self.write_bits(data | ((parity(data) ^ data_parity_error) << 32), 33)
        return ack, None

    async def retry(self, *args, tries=10, **kwargs):
        """Repeats a packet while the target answers WAIT, as a debugger would."""
        for _ in range(tries):
            ack, value = await self.transfer(*args, **kwargs)
            if ack != ACK_WAIT:
                return ack, value
        raise AssertionError("still WAIT")


async def start(dut):
    host = await reset_chip(dut, HALF_PERIOD)
    for offset, word in enumerate(PROGRAM["words"]):
        await host.write(ADDR_INSTR + offset, word)
    await host.write(SM0 + EXECCTRL, (PROGRAM["wrap"] << 12) | (PROGRAM["wrap_target"] << 7))
    await host.write(SM0 + SHIFTCTRL, SHIFTCTRL_SWD)
    await host.write(SM0 + PINCTRL, PINCTRL_SWD)
    await host.write(SM0 + PINS_INIT, 0)
    await host.write(SM0 + PINDIRS_INIT, 1 << PIN_SWCLK)  # SWDIO starts released
    await host.write(ADDR_CTRL, 0x1)
    return SwdHost(host)


async def connect(dut, **target_args):
    """Switch from JTAG, line reset, then the DPIDR read that must follow."""
    target = SwdTarget(dut, **target_args)
    swd = await start(dut)
    await swd.jtag_to_swd()
    assert target.mode == "swd"
    assert await swd.transfer(DP, 1, DP_DPIDR) == (ACK_OK, DPIDR)
    return swd, target


@cocotb.test()
async def test_switch_and_read_dpidr(dut):
    """JTAG-to-SWD then DPIDR. SWDIO never has two drivers or changes on a rise; SWCLK runs at clk/5."""
    swd, target = await connect(dut)
    assert await swd.transfer(DP, 1, DP_CTRL_STAT) == (ACK_OK, 0)
    assert target.contention == 0 and target.setup_violations == 0
    gaps = {b - a for a, b in zip(target.rises, target.rises[1:])}
    assert min(gaps) == 5, f"SWCLK rise spacing {sorted(gaps)}"


@cocotb.test()
async def test_ap_write_then_posted_read(dut):
    """AP reads are posted: each returns the previous one's value, and RDBUFF holds the last."""
    swd, target = await connect(dut)
    values = [random.getrandbits(32) for _ in range(2)]
    assert await swd.transfer(DP, 0, DP_SELECT, 0x10) == (ACK_OK, None)  # AP bank 1
    for addr, value in zip((0x0, 0x4), values):
        assert await swd.transfer(AP, 0, addr, value) == (ACK_OK, None)
    assert target.ap == {0x10: values[0], 0x14: values[1]}
    assert (await swd.transfer(AP, 1, 0x0))[1] == 0  # nothing read before
    assert (await swd.transfer(AP, 1, 0x4))[1] == values[0]
    assert await swd.transfer(DP, 1, DP_RDBUFF) == (ACK_OK, values[1])
    assert target.contention == 0


@cocotb.test()
async def test_wait_is_retried(dut):
    """A slow AP answers WAIT. The packet ends after the ACK, and the retry succeeds."""
    swd, target = await connect(dut, ap_waits=3)
    value = random.getrandbits(32)
    assert await swd.retry(AP, 0, 0x8, value) == (ACK_OK, None)
    assert target.acks.count(ACK_WAIT) == 3
    assert target.ap[0x8] == value
    assert await swd.transfer(DP, 1, DP_DPIDR) == (ACK_OK, DPIDR)  # still in step after the WAITs
    assert target.contention == 0


@cocotb.test()
async def test_bad_request_parity_is_ignored(dut):
    """A request with bad parity gets no reply. A line reset and a DPIDR read recover."""
    swd, target = await connect(dut)
    assert await swd.transfer(DP, 1, DP_CTRL_STAT, request_parity_error=True) == (ACK_NONE, None)
    await swd.line_reset()
    assert await swd.transfer(DP, 1, DP_DPIDR) == (ACK_OK, DPIDR)
    assert target.contention == 0


@cocotb.test()
async def test_write_data_parity_error_faults_until_abort(dut):
    """Bad write parity sets WDATAERR: AP accesses FAULT until ABORT.WDERRCLR."""
    swd, target = await connect(dut)
    assert await swd.transfer(AP, 0, 0x0, 0x1234, data_parity_error=True) == (ACK_OK, None)
    assert 0x0 not in target.ap
    assert await swd.transfer(AP, 1, 0x0) == (ACK_FAULT, None)
    assert await swd.transfer(DP, 1, DP_CTRL_STAT) == (ACK_OK, CTRL_STAT_WDATAERR)
    assert await swd.transfer(DP, 0, DP_ABORT, ABORT_WDERRCLR) == (ACK_OK, None)
    assert await swd.transfer(AP, 0, 0x0, 0x1234) == (ACK_OK, None)
    assert target.ap[0x0] == 0x1234
    assert target.contention == 0
