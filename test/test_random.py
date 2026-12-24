# SPDX-License-Identifier: Apache-2.0
"""Seeded random: one xorshift32 per SM, read with IN source 101 (reserved on the RP2040).

RANDSEED is offset 7 of each SM block (0x37, 0x47, 0x57, 0x67). Writing it sets
the state; reading it returns the state, which is the value the next IN gets.
A seed of 0 would stick, so it becomes 0x2545F491 ^ SM number, the reset seed.
Every IN that completes takes the low n bits and steps the generator once; a
stalled IN doesn't step it.
"""

import cocotb
from cocotb.triggers import ClockCycles

from test_four_sms import EXECCTRL_NO_WRAP, PUSH, RXF, SHIFTCTRL, load, only, regs
from test_judge import AUTOPUSH, SHIFT_RIGHT, nop
from test_links import drain
from test_uart_tx import ADDR_CTRL, reset_chip

HALF_PERIOD = 4
RANDSEED, EXECCTRL = 7, 3
MASK = 0xFFFF_FFFF
DEFAULT_SEED = 0x2545_F491


def in_rand(bits):
    return 0x40A0 | (bits & 0x1F)


def xorshift(x):
    x ^= (x << 13) & MASK
    x ^= x >> 17
    x ^= (x << 5) & MASK
    return x


def stream(seed, count):
    values = []
    for _ in range(count):
        values.append(seed)
        seed = xorshift(seed)
    return values


async def start(dut, programs):
    host = await reset_chip(dut, HALF_PERIOD)
    for sm, words in programs.items():
        await host.write(regs(sm) + EXECCTRL, EXECCTRL_NO_WRAP)
        await load(host, words, only(sm))
    return host


RAND_FOREVER = [in_rand(32), 0]  # with autopush: stalls on a full RX FIFO


@cocotb.test()
async def test_each_sm_follows_its_seed(dut):
    host = await start(dut, {sm: RAND_FOREVER for sm in range(4)})
    seeds = [0x1234_5678, 0xDEAD_BEEF, 0x0000_0001, 0x8000_0000]
    for sm, seed in enumerate(seeds):
        await host.write(regs(sm) + SHIFTCTRL, SHIFT_RIGHT | AUTOPUSH)
        await host.write(regs(sm) + RANDSEED, seed)
    await host.write(ADDR_CTRL, 0b1111)
    for sm, seed in enumerate(seeds):  # the FIFOs fill and stall; no value may be skipped
        assert await drain(host, sm, 12) == stream(seed, 12), f"SM{sm}"


@cocotb.test()
async def test_same_seed_gives_the_same_stream_whatever_the_others_do(dut):
    slow = [in_rand(32), PUSH, nop(31), 0]
    host = await start(dut, {1: RAND_FOREVER, 2: RAND_FOREVER, 3: slow})
    for sm in (1, 2):
        await host.write(regs(sm) + SHIFTCTRL, SHIFT_RIGHT | AUTOPUSH)
    for sm in (1, 2, 3):  # SM3's slow program pushes for itself
        await host.write(regs(sm) + RANDSEED, 0xCAFE_F00D)
    await host.write(ADDR_CTRL, 0b1110)
    for _ in range(3):
        await drain(host, 1, 4)  # SM1 runs ahead; that mustn't move SM2's or SM3's sequence
    want = stream(0xCAFE_F00D, 8)
    assert await drain(host, 2, 8) == want
    assert await drain(host, 3, 8) == want


@cocotb.test()
async def test_reset_seeds_differ_per_sm(dut):
    host = await reset_chip(dut, HALF_PERIOD)
    seeds = [await host.read(regs(sm) + RANDSEED) for sm in range(4)]
    assert seeds == [DEFAULT_SEED ^ sm for sm in range(4)]


@cocotb.test()
async def test_zero_seed_becomes_the_default(dut):
    host = await reset_chip(dut, HALF_PERIOD)
    for sm in range(4):
        await host.write(regs(sm) + RANDSEED, 0x1111_1111)
        await host.write(regs(sm) + RANDSEED, 0)
        assert await host.read(regs(sm) + RANDSEED) == DEFAULT_SEED ^ sm


@cocotb.test()
async def test_short_in_takes_low_bits_and_steps_once(dut):
    in_x_32 = 0x4020  # another source in between must not step the generator
    host = await start(dut, {2: [in_rand(8), PUSH, in_x_32, PUSH, in_rand(32), PUSH, 6]})
    seed = 0x0BAD_C0DE
    await host.write(regs(2) + RANDSEED, seed)
    await host.write(ADDR_CTRL, 0b0100)
    await ClockCycles(dut.clk, 20)
    first, x, second = await drain(host, 2, 3)
    assert first == (seed & 0xFF) << 24  # shifted in from the left
    assert x == 0
    assert second == xorshift(seed)


@cocotb.test()
async def test_randseed_reads_the_next_value(dut):
    host = await start(dut, {2: [in_rand(32), PUSH, in_rand(32), PUSH, in_rand(32), PUSH, 6]})
    seed = 0x5EED_5EED
    await host.write(regs(2) + RANDSEED, seed)
    await host.write(ADDR_CTRL, 0b0100)
    await ClockCycles(dut.clk, 20)
    assert await host.read(regs(2) + RANDSEED) == stream(seed, 4)[3]
    assert await drain(host, 2, 3) == stream(seed, 3)
