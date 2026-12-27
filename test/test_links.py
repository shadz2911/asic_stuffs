# SPDX-License-Identifier: Apache-2.0
"""FIFO links: an SM's TX FIFO fed from another SM's RX FIFO, with no host in between.

Two fixed pairs, so a man in the middle can forward both ways at once.
LINK (0x27): [0] SM1's RX FIFO feeds SM2's TX FIFO, [1] SM3's RX FIFO feeds SM0's.
While linked, host writes to that TX FIFO and host reads of that RX FIFO are
dropped and flagged as TXOVER and RXUNDER in FDEBUG.

Programs used: `echo` (pull, copy OSR to ISR, push) and `invert` (the same with
mov isr, ~osr), so each stage leaves a mark on the data.
"""

import random

import cocotb
from cocotb.triggers import ClockCycles

from test_four_sms import EXECCTRL_NO_WRAP, MOV_ISR_OSR, PULL, PUSH, RXF, TXF, load_for, regs
from test_judge import ADDR_FDEBUG, RXSTALL, RXUNDER, TXOVER
from test_uart_tx import ADDR_CTRL, reset_chip

HALF_PERIOD = 4
ADDR_LINK = 0x27
EXECCTRL = 3
MOV_ISR_NOT_OSR = 0xA0CF
MASK = 0xFFFF_FFFF
FIFO_DEPTH = {0: 4, 1: 4, 2: 2, 3: 2}  # per SM; SM2/SM3 are 2 deep (project.v)

ECHO = [PULL, MOV_ISR_OSR, PUSH, 0]
INVERT = [PULL, MOV_ISR_NOT_OSR, PUSH, 0]

# source SM -> (destination SM, its LINK bit)
PAIRS = {1: (2, 0b01), 3: (0, 0b10)}


async def start(dut, programs):
    """programs: {sm: words}. Each SM runs its own copy (SM3's at SM3_BASE: see load_for)."""
    host = await reset_chip(dut, HALF_PERIOD)
    for sm, words in programs.items():
        await host.write(regs(sm) + EXECCTRL, EXECCTRL_NO_WRAP)
        await load_for(host, sm, words)
    return host


async def drain(host, sm, count, tries=200):
    """Reads `count` words from an RX FIFO, waiting for each one."""
    words = []
    for _ in range(tries):
        if len(words) == count:
            return words
        fstat = await host.read(0x21)
        if not fstat & (1 << (8 + sm)):
            words.append(await host.read(regs(sm) + RXF))
    assert False, f"SM{sm}: only {len(words)} of {count} words arrived: {words}"


async def drain_all(host, sm):
    words = []
    while not await host.read(0x21) & (1 << (8 + sm)):
        words.append(await host.read(regs(sm) + RXF))
    return words


@cocotb.test()
async def test_link_register_reads_back(dut):
    host = await reset_chip(dut, HALF_PERIOD)
    assert await host.read(ADDR_LINK) == 0
    await host.write(ADDR_LINK, MASK)
    assert await host.read(ADDR_LINK) == 0b11


@cocotb.test()
@cocotb.parametrize(src=[1, 3])
async def test_words_pass_through_a_link_in_order(dut, src):
    """host -> echo -> link -> invert -> host, more words than all the FIFOs hold."""
    dst, bit = PAIRS[src]
    host = await start(dut, {src: ECHO, dst: INVERT})
    await host.write(ADDR_LINK, bit)
    await host.write(ADDR_CTRL, (1 << src) | (1 << dst))
    words = [random.getrandbits(32) for _ in range(20)]
    got = []
    for word in words:
        await host.write(regs(src) + TXF, word)
        got += await drain(host, dst, 1)
    assert got == [~w & MASK for w in words]
    assert await host.read(ADDR_FDEBUG) & ~(0xF << 24) == 0  # TXSTALL is expected: the SMs wait on PULL


@cocotb.test()
async def test_both_directions_at_once(dut):
    """The man in the middle: SM1 -> SM2 and SM3 -> SM0 both linked, words interleaved."""
    host = await start(dut, {0: INVERT, 1: ECHO, 2: INVERT, 3: ECHO})
    await host.write(ADDR_LINK, 0b11)
    await host.write(ADDR_CTRL, 0b1111)
    to_2 = [random.getrandbits(32) for _ in range(10)]
    to_0 = [random.getrandbits(32) for _ in range(10)]
    got_2, got_0 = [], []
    for a, b in zip(to_2, to_0):
        await host.write(regs(1) + TXF, a)
        await host.write(regs(3) + TXF, b)
        got_2 += await drain(host, 2, 1)
        got_0 += await drain(host, 0, 1)
    assert got_2 == [~w & MASK for w in to_2]
    assert got_0 == [~w & MASK for w in to_0]


@cocotb.test()
@cocotb.parametrize(src=[1, 3])
async def test_a_full_destination_holds_words_back_without_loss(dut, src):
    dst, bit = PAIRS[src]
    host = await start(dut, {src: ECHO, dst: INVERT})
    await host.write(ADDR_LINK, bit)
    await host.write(ADDR_CTRL, 1 << src)  # the destination isn't running, so its TX FIFO fills
    # source TX FIFO, source ISR waiting to push, source RX FIFO, destination TX FIFO
    capacity = 2 * FIFO_DEPTH[src] + 1 + FIFO_DEPTH[dst]
    words = list(range(1, capacity + 1))
    for word in words:
        await host.write(regs(src) + TXF, word)
    await ClockCycles(dut.clk, 50)
    fdebug = await host.read(ADDR_FDEBUG)
    assert fdebug & (1 << (RXSTALL + src)), f"SM{src} should be stalled on its full RX FIFO"
    assert not fdebug & (0xF << TXOVER), "no host write was dropped"
    await host.write(ADDR_CTRL, (1 << src) | (1 << dst))
    assert await drain(host, dst, capacity) == [~w & MASK for w in words]


@cocotb.test()
@cocotb.parametrize(src=[1, 3])
async def test_host_cannot_read_a_linked_rx_fifo(dut, src):
    dst, bit = PAIRS[src]
    host = await start(dut, {src: ECHO})
    for _ in range(FIFO_DEPTH[dst]):
        await host.write(regs(dst) + TXF, 0)  # the destination isn't running: its TX FIFO stays full
    await host.write(ADDR_CTRL, 1 << src)
    await host.write(regs(src) + TXF, 0xAAAA_5555)
    await ClockCycles(dut.clk, 20)
    await host.write(ADDR_LINK, bit)  # the word can't move: the destination is full
    assert await host.read(regs(src) + RXF) == 0
    assert await host.read(ADDR_FDEBUG) & (0xF << RXUNDER) == (1 << src) << RXUNDER
    await host.write(ADDR_LINK, 0)
    assert await host.read(regs(src) + RXF) == 0xAAAA_5555, "the blocked read must not pop"


@cocotb.test()
@cocotb.parametrize(src=[1, 3])
async def test_host_cannot_write_a_linked_tx_fifo(dut, src):
    dst, bit = PAIRS[src]
    host = await start(dut, {})
    await host.write(ADDR_LINK, bit)
    await host.write(regs(dst) + TXF, 0x1234)
    assert await host.read(ADDR_FDEBUG) & (0xF << TXOVER) == (1 << dst) << TXOVER
    await host.write(ADDR_LINK, 0)
    assert await host.read(0x21) & (1 << (24 + dst)), f"SM{dst}'s TX FIFO should still be empty"


@cocotb.test()
async def test_unpaired_fifos_stay_with_the_host(dut):
    """With both links on, SM0's and SM2's RX FIFOs and SM1's and SM3's TX FIFOs are still the host's."""
    host = await start(dut, {0: ECHO, 2: ECHO})
    await host.write(ADDR_LINK, 0b11)
    await host.write(ADDR_CTRL, 0b0101)
    await host.write(regs(1) + TXF, 0x1111)
    await host.write(regs(3) + TXF, 0x3333)
    fstat = await host.read(0x21)
    assert not fstat & (1 << 25) and not fstat & (1 << 27), "host writes to SM1/SM3 TX were dropped"
    assert await host.read(ADDR_FDEBUG) & (0xF << TXOVER) == 0
    # SM0 and SM2 aren't fed by the host while linked, so their RX FIFOs stay empty and readable
    assert await host.read(regs(0) + RXF) == 0
    assert await host.read(regs(2) + RXF) == 0
    assert await host.read(ADDR_FDEBUG) & (0xF << RXUNDER) == 0b0101 << RXUNDER  # empty, not blocked
    await host.write(ADDR_FDEBUG, MASK)
    await host.write(ADDR_LINK, 0)
    await host.write(regs(0) + TXF, 0xA0)
    await host.write(regs(2) + TXF, 0xA2)
    assert await drain(host, 0, 1) == [0xA0]
    assert await drain(host, 2, 1) == [0xA2]


@cocotb.test()
@cocotb.parametrize(src=[1, 3])
async def test_unlinking_while_running_neither_loses_nor_repeats(dut, src):
    """Half the words go through the link, then it's turned off; every word comes out exactly once."""
    dst, bit = PAIRS[src]
    host = await start(dut, {src: ECHO, dst: INVERT})
    await host.write(ADDR_LINK, bit)
    await host.write(ADDR_CTRL, (1 << src) | (1 << dst))
    # Nothing is drained until the end, so each half must fit where it ends up: the first
    # in the destination (TX FIFO, ISR, RX FIFO), the second in the source's TX FIFO.
    first = 2 * FIFO_DEPTH[dst] + 1
    words = list(range(1, first + FIFO_DEPTH[src] + 1))
    for word in words[:first]:
        await host.write(regs(src) + TXF, word)
    await host.write(ADDR_LINK, 0)
    for word in words[first:]:
        await host.write(regs(src) + TXF, word)
    await ClockCycles(dut.clk, 100)
    linked = [~w & MASK for w in await drain_all(host, dst)]
    direct = await drain_all(host, src)
    assert sorted(linked + direct) == words, (linked, direct)
    assert linked == sorted(linked) and direct == sorted(direct)
