# SPDX-License-Identifier: Apache-2.0
"""FIFO links: an SM's TX FIFO fed from another SM's RX FIFO, with no host in between.

LINK (0x27) has 3 bits per TX FIFO, SM0 lowest: [2] linked, [1:0] source SM.
Several TX FIFOs on one source get every word (broadcast), and a word only moves
when all of them have room. While linked, host writes to that TX FIFO and host
reads of that RX FIFO are dropped and flagged as TXOVER and RXUNDER in FDEBUG.

Programs used: `echo` (pull, copy OSR to ISR, push) and `invert` (the same with
mov isr, ~osr), so each stage leaves a mark on the data.
"""

import random

import cocotb
from cocotb.triggers import ClockCycles

from test_four_sms import EXECCTRL_NO_WRAP, MOV_ISR_OSR, PULL, PUSH, RXF, TXF, load, only, regs
from test_judge import ADDR_FDEBUG, RXSTALL, RXUNDER, TXOVER
from test_uart_tx import ADDR_CTRL, reset_chip

HALF_PERIOD = 4
ADDR_LINK = 0x27
EXECCTRL = 3
MOV_ISR_NOT_OSR = 0xA0CF
MASK = 0xFFFF_FFFF
FIFO_DEPTH = 4

ECHO = [PULL, MOV_ISR_OSR, PUSH, 0]
INVERT = [PULL, MOV_ISR_NOT_OSR, PUSH, 0]


def link(**sources):
    """link(sm3=1) -> SM3's TX FIFO is fed by SM1's RX FIFO."""
    value = 0
    for name, source in sources.items():
        value |= (0b100 | source) << (3 * int(name[2:]))
    return value


async def start(dut, programs):
    """programs: {sm: words}. Each SM runs from address 0 of its own memory."""
    host = await reset_chip(dut, HALF_PERIOD)
    for sm, words in programs.items():
        await host.write(regs(sm) + EXECCTRL, EXECCTRL_NO_WRAP)
        await load(host, words, only(sm))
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


@cocotb.test()
async def test_link_register_reads_back(dut):
    host = await reset_chip(dut, HALF_PERIOD)
    assert await host.read(ADDR_LINK) == 0
    await host.write(ADDR_LINK, MASK)
    assert await host.read(ADDR_LINK) == 0xFFF


@cocotb.test()
async def test_words_pass_through_a_link_in_order(dut):
    """host -> SM2 echo -> link -> SM3 invert -> host, more words than all the FIFOs hold."""
    host = await start(dut, {2: ECHO, 3: INVERT})
    await host.write(ADDR_LINK, link(sm3=2))
    await host.write(ADDR_CTRL, 0b1100)
    words = [random.getrandbits(32) for _ in range(20)]
    got = []
    for word in words:
        await host.write(regs(2) + TXF, word)
        got += await drain(host, 3, 1)
    assert got == [~w & MASK for w in words]
    assert await host.read(ADDR_FDEBUG) & ~(0xF << 24) == 0  # TXSTALL is expected: the SMs wait on PULL


@cocotb.test()
async def test_a_full_destination_holds_words_back_without_loss(dut):
    host = await start(dut, {2: ECHO, 3: INVERT})
    await host.write(ADDR_LINK, link(sm3=2))
    await host.write(ADDR_CTRL, 0b0100)  # SM3 isn't running, so its TX FIFO fills
    # SM2 TX FIFO, SM2 ISR waiting to push, SM2 RX FIFO, SM3 TX FIFO
    capacity = 3 * FIFO_DEPTH + 1
    words = list(range(1, capacity + 1))
    for word in words:
        await host.write(regs(2) + TXF, word)
    await ClockCycles(dut.clk, 50)
    fdebug = await host.read(ADDR_FDEBUG)
    assert fdebug & (1 << (RXSTALL + 2)), "SM2 should be stalled on its full RX FIFO"
    assert not fdebug & (0xF << TXOVER), "no host write was dropped"
    await host.write(ADDR_CTRL, 0b1100)
    assert await drain(host, 3, capacity) == [~w & MASK for w in words]


@cocotb.test()
async def test_broadcast_gives_every_destination_every_word(dut):
    host = await start(dut, {1: ECHO, 2: ECHO, 3: INVERT})
    await host.write(ADDR_LINK, link(sm2=1, sm3=1))
    await host.write(ADDR_CTRL, 0b1110)
    words = [random.getrandbits(32) for _ in range(10)]
    for word in words:
        await host.write(regs(1) + TXF, word)
    # Each path holds 9 words, so the last one moves only once both are read from
    got2, got3 = [], []
    for _ in words:
        got2 += await drain(host, 2, 1)
        got3 += await drain(host, 3, 1)
    assert got2 == words
    assert got3 == [~w & MASK for w in words]


@cocotb.test()
async def test_broadcast_waits_for_the_slowest_destination(dut):
    host = await start(dut, {1: ECHO, 2: ECHO, 3: INVERT})
    await host.write(ADDR_LINK, link(sm2=1, sm3=1))
    await host.write(ADDR_CTRL, 0b0110)  # SM3 stopped: its TX FIFO takes 4 words, then nothing moves
    words = list(range(100, 108))
    for word in words:
        await host.write(regs(1) + TXF, word)
    await ClockCycles(dut.clk, 50)
    # SM2 got only the words SM3's FIFO also took
    assert await drain(host, 2, FIFO_DEPTH) == words[:FIFO_DEPTH]
    await ClockCycles(dut.clk, 50)
    assert await host.read(0x21) & (1 << (8 + 2)), "SM2 got a word SM3 couldn't take"
    await host.write(ADDR_CTRL, 0b1110)
    assert await drain(host, 2, len(words) - FIFO_DEPTH) == words[FIFO_DEPTH:]
    assert await drain(host, 3, len(words)) == [~w & MASK for w in words]


@cocotb.test()
async def test_host_cannot_read_a_linked_rx_fifo(dut):
    host = await start(dut, {0: ECHO})
    for _ in range(FIFO_DEPTH):
        await host.write(regs(1) + TXF, 0)  # SM1 isn't running: its TX FIFO stays full
    await host.write(ADDR_CTRL, 0b0001)
    await host.write(regs(0) + TXF, 0xAAAA_5555)
    await ClockCycles(dut.clk, 20)
    await host.write(ADDR_LINK, link(sm1=0))  # the word can't move: SM1's TX FIFO is full
    assert await host.read(regs(0) + RXF) == 0
    assert await host.read(ADDR_FDEBUG) & (0xF << RXUNDER) == 0b0001 << RXUNDER
    await host.write(ADDR_LINK, 0)
    assert await host.read(regs(0) + RXF) == 0xAAAA_5555, "the blocked read must not pop"


@cocotb.test()
async def test_host_cannot_write_a_linked_tx_fifo(dut):
    host = await start(dut, {})
    await host.write(ADDR_LINK, link(sm1=0))
    await host.write(regs(1) + TXF, 0x1234)
    assert await host.read(ADDR_FDEBUG) & (0xF << TXOVER) == 0b0010 << TXOVER
    await host.write(ADDR_LINK, 0)
    assert await host.read(0x21) & (1 << 25), "SM1's TX FIFO should still be empty"


@cocotb.test()
async def test_switching_a_link_while_running_neither_loses_nor_repeats(dut):
    """SM2's output goes to SM3, then mid-stream to SM1; every word comes out exactly once."""
    host = await start(dut, {1: ECHO, 2: ECHO, 3: INVERT})
    await host.write(ADDR_LINK, link(sm3=2))
    await host.write(ADDR_CTRL, 0b1110)
    words = list(range(1, 17))
    for word in words[:8]:
        await host.write(regs(2) + TXF, word)
    await host.write(ADDR_LINK, link(sm1=2))
    for word in words[8:]:
        await host.write(regs(2) + TXF, word)
    await ClockCycles(dut.clk, 100)
    to_sm3 = [~w & MASK for w in await drain_all(host, 3)]
    to_sm1 = await drain_all(host, 1)
    assert sorted(to_sm3 + to_sm1) == words, (to_sm3, to_sm1)
    assert to_sm3 == sorted(to_sm3) and to_sm1 == sorted(to_sm1)


async def drain_all(host, sm):
    words = []
    while not await host.read(0x21) & (1 << (8 + sm)):
        words.append(await host.read(regs(sm) + RXF))
    return words
