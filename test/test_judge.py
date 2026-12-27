# SPDX-License-Identifier: Apache-2.0
"""Tester features: the shared timestamp, FDEBUG and the trigger pin.

- TIME (0x26) counts every clk from reset; a host write zeroes it. Programs read
  it with IN source 100, which is reserved on the RP2040.
- FDEBUG (0x24) follows RP2040 3.7: sticky TXSTALL, TXOVER, RXUNDER and RXSTALL
  per SM, write 1 to clear. A non-blocking PUSH to a full RX FIFO sets RXSTALL.
- uo_out[0] is the trigger: high while any IRQ flag picked by TRIGGER (0x25) is set.
"""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from test_four_sms import EXECCTRL_NO_WRAP, MOV_ISR_X, PULL, PUSH, RXF, SHIFTCTRL, TXF, load, load_for, only, regs, set_x
from test_uart_tx import ADDR_CTRL, reset_chip

HALF_PERIOD = 4
ADDR_IRQ, ADDR_FDEBUG, ADDR_TRIGGER, ADDR_TIME = 0x22, 0x24, 0x25, 0x26
CLKDIV, EXECCTRL = 2, 3
TXSTALL, TXOVER, RXUNDER, RXSTALL = 24, 16, 8, 0  # FDEBUG field offsets
SHIFT_RIGHT = (1 << 19) | (1 << 18)
AUTOPULL, AUTOPUSH = 1 << 17, 1 << 16

PUSH_NOBLOCK, PULL_NOBLOCK = 0x8000, 0x8080


def in_time(bits):
    return 0x4080 | (bits & 0x1F)


def out_x(bits):
    return 0x6020 | (bits & 0x1F)


def in_x(bits):
    return 0x4020 | (bits & 0x1F)


def nop(delay):
    return 0xA042 | (delay << 8)  # mov y, y


def irq_set(index, delay=0):
    return 0xC000 | (delay << 8) | index


def irq_clear(index):
    return 0xC040 | index


async def start(dut):
    host = await reset_chip(dut, HALF_PERIOD)
    for sm in range(4):
        await host.write(regs(sm) + EXECCTRL, EXECCTRL_NO_WRAP)
    return host


def trigger(dut):
    return dut.uo_out.value.to_unsigned() & 1


# ---------------- timestamp ----------------

@cocotb.test()
async def test_timestamp_counts_clocks_not_ticks(dut):
    host = await start(dut)
    delay = 20
    program = [in_time(32), PUSH, nop(delay), in_time(32), PUSH, 5]  # the INs run 3 + delay ticks apart
    await load(host, program, only(2) | only(3))
    await host.write(regs(3) + CLKDIV, 3 << 16)
    await host.write(ADDR_CTRL, 0b1100)
    await ClockCycles(dut.clk, 300)
    for sm, clocks_per_tick in ((2, 1), (3, 3)):
        first, second = await host.read(regs(sm) + RXF), await host.read(regs(sm) + RXF)
        assert second - first == (3 + delay) * clocks_per_tick, f"SM{sm}: {first} then {second}"
    assert await host.read(ADDR_FDEBUG) == 0  # reading a non-empty RXF is no underflow


@cocotb.test()
async def test_every_sm_reads_the_same_time(dut):
    host = await start(dut)
    await load(host, [in_time(32), PUSH, 2])
    await host.write(ADDR_CTRL, 0b1111)  # all four start on the same clock
    await ClockCycles(dut.clk, 20)
    times = [await host.read(regs(sm) + RXF) for sm in range(4)]
    assert len(set(times)) == 1 and times[0] != 0, times


@cocotb.test()
async def test_short_in_takes_the_low_bits(dut):
    host = await start(dut)
    await load(host, [in_time(32), PUSH, in_time(8), PUSH, 4], only(2))
    await host.write(ADDR_CTRL, 0b0100)
    await ClockCycles(dut.clk, 20)
    full, low = await host.read(regs(2) + RXF), await host.read(regs(2) + RXF)
    assert low == ((full + 2) & 0xFF) << 24  # shifted in from the left: SHIFTCTRL shifts right


@cocotb.test()
async def test_host_reads_and_zeroes_time(dut):
    host = await start(dut)
    first = await host.read(ADDR_TIME)
    second = await host.read(ADDR_TIME)
    assert 0 < first < second, (first, second)
    await host.write(ADDR_TIME, 0xFFFF_FFFF)  # any write zeroes it
    after = await host.read(ADDR_TIME)
    assert after < second - first, f"{after} clocks after zeroing; one read takes {second - first}"
    await load(host, [in_time(32), PUSH, 2], only(2))
    await host.write(ADDR_TIME, 0)
    await host.write(ADDR_CTRL, 0b0100)
    await ClockCycles(dut.clk, 20)
    assert await host.read(regs(2) + RXF) < 2 * (second - first)  # one write and 20 clocks since zeroing


# ---------------- FDEBUG ----------------

@cocotb.test()
async def test_txstall_on_blocking_pull_and_autopull_only(dut):
    host = await start(dut)
    await load(host, [PULL_NOBLOCK, 1], only(0))  # empty FIFO: copies X, no stall
    await load(host, [PULL, 1], only(2))
    await load_for(host, 3, [out_x(32), 1])
    await host.write(regs(3) + SHIFTCTRL, SHIFT_RIGHT | AUTOPULL)
    assert await host.read(ADDR_FDEBUG) == 0
    await host.write(ADDR_CTRL, 0b1101)
    await ClockCycles(dut.clk, 20)
    assert await host.read(ADDR_FDEBUG) == 0b1100 << TXSTALL
    for sm in (2, 3):
        await host.write(regs(sm) + TXF, 0x1234)  # both stalls end
    await host.write(ADDR_FDEBUG, 0b0100 << TXSTALL)
    assert await host.read(ADDR_FDEBUG) == 0b1000 << TXSTALL  # only the written bit clears
    await host.write(ADDR_FDEBUG, 0xFFFF_FFFF)
    assert await host.read(ADDR_FDEBUG) == 0  # nothing stalls any more


@cocotb.test()
async def test_rxstall_on_full_fifo_and_dropped_push(dut):
    host = await start(dut)
    await load(host, [PUSH_NOBLOCK, 1], only(0))  # one push into an empty FIFO: no flag
    await load(host, [in_x(32), 0], only(1))  # autopush
    await host.write(regs(1) + SHIFTCTRL, SHIFT_RIGHT | AUTOPUSH)
    await load(host, [set_x(5), MOV_ISR_X, PUSH, 0], only(2))  # blocking push
    await load_for(host, 3, [PUSH_NOBLOCK, 0])  # drops data once full
    await host.write(ADDR_CTRL, 0b1111)
    await ClockCycles(dut.clk, 50)
    assert await host.read(ADDR_FDEBUG) == 0b1110 << RXSTALL


@cocotb.test()
async def test_txover_and_rxunder_from_the_host(dut):
    host = await start(dut)
    for _ in range(4):
        await host.write(regs(1) + TXF, 0)  # fills the FIFO: no flag yet
    await host.read(regs(3) + RXF)  # empty
    assert await host.read(ADDR_FDEBUG) == 0b1000 << RXUNDER
    await host.write(regs(1) + TXF, 0)  # one too many
    assert await host.read(ADDR_FDEBUG) == (0b0010 << TXOVER) | (0b1000 << RXUNDER)
    await host.write(ADDR_FDEBUG, 0b1000 << RXUNDER)
    assert await host.read(ADDR_FDEBUG) == 0b0010 << TXOVER


# ---------------- trigger ----------------

async def trigger_settles_at(dut, level, cycles=5):
    await ClockCycles(dut.clk, cycles)
    await FallingEdge(dut.clk)
    assert trigger(dut) == level, f"trigger is {trigger(dut)}, wanted {level}"


@cocotb.test()
async def test_trigger_follows_the_masked_flags(dut):
    host = await start(dut)
    await load(host, [irq_set(5), 1], only(2))
    await load_for(host, 3, [irq_set(3), 1])
    await host.write(ADDR_TRIGGER, 1 << 3)
    assert await host.read(ADDR_TRIGGER) == 1 << 3
    await host.write(ADDR_CTRL, 0b0100)
    await trigger_settles_at(dut, 0)  # flag 5 isn't in the mask
    await host.write(ADDR_CTRL, 0b1100)
    await trigger_settles_at(dut, 1)
    await host.write(ADDR_IRQ, 1 << 3)  # the host clears flag 3
    await trigger_settles_at(dut, 0)
    await host.write(ADDR_TRIGGER, 1 << 5)
    await trigger_settles_at(dut, 1)
    await host.write(ADDR_TRIGGER, 0)
    await trigger_settles_at(dut, 0)


@cocotb.test()
async def test_program_makes_a_trigger_pulse(dut):
    host = await start(dut)
    await load(host, [irq_set(3, delay=7), irq_clear(3), 2], only(2))
    await host.write(ADDR_TRIGGER, 1 << 3)
    high = []

    async def count():
        while True:
            await FallingEdge(dut.clk)
            high.append(trigger(dut))

    counter = cocotb.start_soon(count())
    await host.write(ADDR_CTRL, 0b0100)
    await ClockCycles(dut.clk, 100)
    counter.cancel()
    high = sum(high)
    assert high == 8, f"pulse was {high} clocks, wanted 8 (irq set with delay 7, then irq clear)"
