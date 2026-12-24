# SPDX-License-Identifier: Apache-2.0
"""Stuffing off: writing 1 to helper pin 12 stops the stuffer inserting bits.

Used to send stuffing errors on purpose, and CAN error flags (6 dominant bits,
Bosch CAN 2.0 Part B 3.2.3). While it's on, the run count starts again on every
bit, so after it's turned off the next run is counted from the last bit sent.

Setup: CAN mode (single-ended, stuff after 5 equal bits of either level, no
NRZI). SM0 sends on uio[0] with `out pins, 5` over pins 8-12, so each 5-bit
group is [bit, EOP 0, CRC 0, listen 0, stuffing off]. The bus model loops TX
back to RX (uio[1]). SM1 listens on the same bus and sets IRQ 0 when its
unstuffer reports a stuffing error, which the trigger pin shows.
"""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from test_four_sms import RXF, load, only, regs
from test_judge import ADDR_TRIGGER
from test_uart_tx import ADDR_CTRL, reset_chip

HALF_PERIOD = 4
EXECCTRL, SHIFTCTRL, PINCTRL, HELPERCTRL = 3, 4, 5, 0xB
BIT = 16  # clocks per bit
CAN_HELPERS = 1 | (5 << 3) | (1 << 6) | (1 << 7) | (BIT << 16)  # D+ = TX = uio[0], RX = uio[1]

SEND = [0x6005 | ((BIT - 1) << 8)]  # out pins, 5 [15], wrapping onto itself
SEND_SHIFTCTRL = (30 << 25) | (1 << 19) | (1 << 17)  # 6 groups per word, shift right, autopull
SEND_PINCTRL = (5 << 20) | 8  # OUT pins 8-12

LISTEN_FOR_STUFF_ERROR = [0xE001, 0x20A4, 0xC000, 3]  # set pins 1 (listen); wait 1 pin 12; irq set 0
LISTEN_PINCTRL = (1 << 26) | (8 << 15) | (11 << 5)  # SET pin 11, IN base 8


def stuffed(bits, off):
    """What should go on the line: a complement after 5 equal bits, except while stuffing is off."""
    line, last, run = [], None, 0
    for bit, no_stuff in zip(bits, off):
        line.append(bit)
        if no_stuff:
            last, run = bit, 1  # the count starts again at this bit
            continue
        run = run + 1 if bit == last else 1
        last = bit
        if run == 5:
            line.append(1 - bit)
            last, run = 1 - bit, 1
    return line


def words(bits, off):
    groups = [bit | (int(no_stuff) << 4) for bit, no_stuff in zip(bits, off)]
    return [sum(g << (5 * i) for i, g in enumerate(groups[n:n + 6])) for n in range(0, len(groups), 6)]


class Bus:
    """A CAN bus with only this chip on it: RX follows TX, and the line idles recessive (1)."""

    def __init__(self, dut):
        self.dut, self.levels, self.triggers, self.driven = dut, [], [], []
        cocotb.start_soon(self._run())

    def line(self):
        out, oe = self.dut.uio_out.value.to_unsigned(), self.dut.uio_oe.value.to_unsigned()
        return out & 1 if oe & 1 else 1

    async def _run(self):
        while True:
            await FallingEdge(self.dut.clk)
            level = self.line()
            self.dut.uio_in.value = 0xFD | (level << 1)
            self.levels.append(level)
            self.driven.append(self.dut.uio_oe.value.to_unsigned() & 1)
            self.triggers.append(self.dut.uo_out.value.to_unsigned() & 1)

    def frame_start(self):
        return self.driven.index(1)  # the line driver turns on with the first bit

    def bits(self, count):
        start = self.frame_start()
        return [self.levels[start + BIT // 2 + k * BIT] for k in range(count)]


async def start(dut, bits, off, listen=False):
    host = await reset_chip(dut, HALF_PERIOD)
    bus = Bus(dut)
    await host.write(regs(0) + EXECCTRL, 0)  # wrap 0 -> 0
    await host.write(regs(0) + SHIFTCTRL, SEND_SHIFTCTRL)
    await host.write(regs(0) + PINCTRL, SEND_PINCTRL)
    await host.write(regs(0) + HELPERCTRL, CAN_HELPERS)
    await load(host, SEND, only(0))
    for word in words(bits, off):
        await host.write(regs(0) + 0, word)
    enable = 0b01
    if listen:
        await host.write(regs(1) + EXECCTRL, 0x0001_F000)
        await host.write(regs(1) + PINCTRL, LISTEN_PINCTRL)
        await host.write(regs(1) + HELPERCTRL, CAN_HELPERS)
        await load(host, LISTEN_FOR_STUFF_ERROR, only(1))
        await host.write(ADDR_TRIGGER, 1 << 0)
        enable = 0b11
    await host.write(ADDR_CTRL, enable)
    return host, bus


async def sent(dut, bus, bits, off):
    want = stuffed(bits, off)
    await ClockCycles(dut.clk, (len(want) + 2) * BIT)
    got = bus.bits(len(want))
    assert got == want, f"\nline: {got}\nwant: {want}"
    return want


@cocotb.test()
async def test_stuffing_on_inserts_after_five(dut):
    bits = [0] * 8 + [1] * 7
    _, bus = await start(dut, bits, [0] * len(bits))
    want = await sent(dut, bus, bits, [0] * len(bits))
    assert want == [0] * 5 + [1] + [0] * 3 + [1] * 5 + [0] + [1] * 2


@cocotb.test()
async def test_stuffing_off_sends_long_runs(dut):
    bits = [0] * 8 + [1] * 7
    off = [1] * len(bits)
    _, bus = await start(dut, bits, off)
    assert await sent(dut, bus, bits, off) == bits


@cocotb.test()
async def test_count_starts_again_after_stuffing_comes_back(dut):
    bits = [0] * 12 + [1]  # the last 1 lets the second stuffed bit out: a pending one waits for the next write
    off = [1, 1, 1] + [0] * 10  # bit 3 starts the run: the stuffed bit follows bit 7
    _, bus = await start(dut, bits, off)
    assert await sent(dut, bus, bits, off) == [0] * 7 + [1] + [0] * 5 + [1, 1]


@cocotb.test()
async def test_off_mid_frame_with_stuffing_either_side(dut):
    bits = [1] * 6 + [0] * 7 + [1] * 6
    off = [0] * 6 + [1] * 7 + [0] * 6
    _, bus = await start(dut, bits, off)
    await sent(dut, bus, bits, off)


@cocotb.test()
async def test_receiver_sees_an_error_flag(dut):
    """6 dominant bits mid-frame with stuffing off: an active error flag."""
    bits = [0, 1, 0, 1, 1, 0, 1] + [0] * 6 + [1] * 4
    off = [0] * 7 + [1] * 6 + [0] * 4
    _, bus = await start(dut, bits, off, listen=True)
    line = await sent(dut, bus, bits, off)
    begin = bus.frame_start()
    flag_end = begin + (line.index(1, 7) + 1) * BIT  # the first 1 after the six 0s, plus one bit
    assert 1 in bus.triggers[begin:flag_end], "SM1 never reported a stuffing error"


@cocotb.test()
async def test_receiver_is_happy_with_stuffing_on(dut):
    bits = [0, 1, 0, 1, 1, 0, 1] + [0] * 6 + [1, 0, 1, 0]
    off = [0] * len(bits)
    _, bus = await start(dut, bits, off, listen=True)
    line = await sent(dut, bus, bits, off)
    begin = bus.frame_start()
    end = begin + len(line) * BIT + 3 * BIT  # the line then holds its last level, which would end in an error
    assert 1 not in bus.triggers[begin:end], "stuff error reported for a correctly stuffed frame"


@cocotb.test()
async def test_disabling_the_sm_turns_stuffing_back_on(dut):
    host, bus = await start(dut, [0, 0, 0], [1, 1, 1])
    await ClockCycles(dut.clk, 5 * BIT)
    await host.write(ADDR_CTRL, 0)
    await host.write(ADDR_CTRL, 0)
    mark = len(bus.levels)
    for word in words([0] * 8, [0] * 8):  # pin 12 is never written this time
        await host.write(regs(0) + 0, word)
    await host.write(ADDR_CTRL, 0b01)
    await ClockCycles(dut.clk, 10 * BIT)
    # The run continues from the last 0 sent, so a stuffed 1 must show up
    assert 1 in bus.levels[mark:], "no stuffed bit: stuffing stayed off across the disable"
