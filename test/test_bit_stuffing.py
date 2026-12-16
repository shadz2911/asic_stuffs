# SPDX-License-Identifier: Apache-2.0
"""Module tests for bit_stuffer and bit_unstuffer (and the bit_counter they share).

Each "slot" is one bit time: the test sets the bit, pulses w_pulse for one clock,
then idles a few clocks, the way pio_sm will drive them. When the stuffer raises
`stuff`, the slot carries the stuffed bit and the SM's bit is held for the next
slot, just as a stalled OUT re-issues.

Run from test/:  PYTHONPATH= make -B -f Makefile.helpers
"""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, Timer

# name: (run length, count runs of either value)
MODES = {"usb": (6, 0), "hdlc": (5, 0), "can": (5, 1)}


def reference_stuff(bits, count, both):
    """What should appear on the line. The first bit after a reset starts a fresh run."""
    line, counter, last, fresh = [], 0, 0, True
    for bit in bits:
        line.append(bit)
        counter = counter + 1 if (not fresh and bit == last and (both or bit)) else 0
        fresh, last = False, bit
        if counter == count - 1:
            last = 1 - last  # the stuffed bit, which starts the next run
            line.append(last)
            counter = 0
    return line


def longest_run(line, both):
    longest = current = 0
    previous = None
    for bit in line:
        counts = both or bit
        current = current + 1 if (counts and bit == previous) else (1 if counts else 0)
        longest = max(longest, current)
        previous = bit
    return longest


async def idle(dut, cycles):
    for _ in range(cycles):
        await FallingEdge(dut.clk)


async def setup(dut, mode):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    count, both = MODES[mode]
    dut.stuff_count.value = count
    dut.both.value = both
    for signal in (dut.st_new_packet, dut.st_data, dut.st_pulse, dut.un_end_packet, dut.un_data, dut.un_pulse):
        signal.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)


async def run_stuffer(dut, bits, gap=lambda: 2):
    """Plays the SM: offers each bit in a slot, and offers it again if the stuffer stalls."""
    line, index = [], 0
    while index < len(bits) or int(dut.st_stuff.value):
        dut.st_data.value = bits[index] if index < len(bits) else 0
        dut.st_pulse.value = 1
        await Timer(1, "ns")  # let the combinational outputs settle
        line.append(int(dut.st_out.value))
        stalled = int(dut.st_stuff.value)
        await FallingEdge(dut.clk)
        dut.st_pulse.value = 0
        if not stalled:
            index += 1
        await idle(dut, gap())
    return line


async def run_unstuffer(dut, line, gap=lambda: 2):
    """Plays the line: one received bit per slot. Returns the bits passed on and the error flag."""
    passed = []
    for bit in line:
        dut.un_data.value = bit
        dut.un_pulse.value = 1
        await Timer(1, "ns")
        if int(dut.un_valid.value):
            passed.append(int(dut.un_out.value))
        await FallingEdge(dut.clk)
        dut.un_pulse.value = 0
        await idle(dut, gap())
    return passed, int(dut.un_error.value)


async def pulse(dut, signal):
    signal.value = 1
    await FallingEdge(dut.clk)
    signal.value = 0


# ---- Stuffer ----


@cocotb.test()
async def test_usb_stuffs_a_zero_after_six_ones(dut):
    await setup(dut, "usb")
    assert await run_stuffer(dut, [1] * 8) == [1, 1, 1, 1, 1, 1, 0, 1, 1]


@cocotb.test()
async def test_usb_five_ones_are_not_stuffed(dut):
    await setup(dut, "usb")
    assert await run_stuffer(dut, [1] * 5 + [0, 1]) == [1, 1, 1, 1, 1, 0, 1]


@cocotb.test()
async def test_usb_ignores_runs_of_zeros(dut):
    await setup(dut, "usb")
    assert await run_stuffer(dut, [0] * 20) == [0] * 20


@cocotb.test()
async def test_usb_stuffed_zero_restarts_the_run(dut):
    # 12 ones need two stuffed zeros, each after exactly six ones
    await setup(dut, "usb")
    assert await run_stuffer(dut, [1] * 12) == [1] * 6 + [0] + [1] * 6 + [0]


@cocotb.test()
async def test_hdlc_stuffs_after_five_ones(dut):
    await setup(dut, "hdlc")
    assert await run_stuffer(dut, [0, 1, 1, 1, 1, 1, 1]) == [0, 1, 1, 1, 1, 1, 0, 1]


@cocotb.test()
async def test_can_stuffs_the_opposite_bit_after_five_identical(dut):
    await setup(dut, "can")
    assert await run_stuffer(dut, [1] * 5 + [1, 0]) == [1] * 5 + [0, 1, 0]


@cocotb.test()
async def test_can_counts_a_run_of_zeros_from_the_first_bit(dut):
    # Straight after reset, five zeros are one run of five: stuff once, after the fifth
    await setup(dut, "can")
    assert await run_stuffer(dut, [0] * 8) == [0] * 5 + [1] + [0] * 3


@cocotb.test()
async def test_can_stuffed_bit_starts_the_next_run(dut):
    # Stuffed 1 after five 0s; then 1 1 1 1 makes five 1s counting the stuffed one
    await setup(dut, "can")
    assert await run_stuffer(dut, [0] * 5 + [1] * 4 + [0]) == [0] * 5 + [1] + [1] * 4 + [0, 0]


@cocotb.test()
async def test_new_packet_forgets_the_run(dut):
    await setup(dut, "usb")
    assert await run_stuffer(dut, [1] * 4) == [1] * 4
    await pulse(dut, dut.st_new_packet)
    assert await run_stuffer(dut, [1] * 4) == [1] * 4, "a run carried across packets"


@cocotb.test()
async def test_stuff_lasts_exactly_one_slot(dut):
    """`stuff` is the SM's stall: it must be high for the stuffed slot only."""
    await setup(dut, "usb")
    stall_slots = []
    for slot, bit in enumerate([1] * 6 + [1, 1]):
        dut.st_data.value = bit
        dut.st_pulse.value = 1
        await Timer(1, "ns")
        stall_slots.append(int(dut.st_stuff.value))
        await FallingEdge(dut.clk)
        dut.st_pulse.value = 0
        await idle(dut, 5)
        assert int(dut.st_stuff.value) == (1 if slot == 5 else 0), f"stuff wrong between slots after slot {slot}"
    assert stall_slots == [0] * 6 + [1, 0]


# ---- Un-stuffer ----


@cocotb.test()
async def test_unstuffer_drops_the_stuffed_bit(dut):
    await setup(dut, "usb")
    passed, error = await run_unstuffer(dut, [1] * 6 + [0] + [1, 0])
    assert passed == [1] * 6 + [1, 0]
    assert not error


@cocotb.test()
async def test_unstuffer_flags_a_missing_stuffed_bit(dut):
    await setup(dut, "usb")
    passed, error = await run_unstuffer(dut, [1] * 7 + [0])
    assert error, "seven ones in a row should be an error"
    assert passed == [1] * 6 + [0], "the bit in the stuffed position should still be dropped"


@cocotb.test()
async def test_unstuffer_error_clears_on_end_packet(dut):
    await setup(dut, "usb")
    _, error = await run_unstuffer(dut, [1] * 7)
    assert error
    await pulse(dut, dut.un_end_packet)
    assert not int(dut.un_error.value), "end_packet didn't clear the error"
    passed, error = await run_unstuffer(dut, [1] * 6 + [0, 1])
    assert passed == [1] * 7 and not error


@cocotb.test()
async def test_unstuffer_valid_only_during_the_pulse(dut):
    await setup(dut, "usb")
    for _ in range(20):
        assert not int(dut.un_valid.value)
        await FallingEdge(dut.clk)


# ---- Both together ----


@cocotb.test()
@cocotb.parametrize(mode=["usb", "hdlc", "can"])
async def test_random_round_trip(dut, mode):
    """Random data with runs: stuffer output must match the reference, never exceed the
    run limit on the line, and the un-stuffer must give the original bits back."""
    count, both = MODES[mode]
    await setup(dut, mode)
    for packet in range(6):
        # Mostly long runs of one value, so stuffing happens a lot
        bits = []
        while len(bits) < 120:
            bits += [random.randint(0, 1)] * random.randint(1, 9)
        bits = bits[:120]

        line = await run_stuffer(dut, bits, gap=lambda: random.randint(0, 3))
        assert line == reference_stuff(bits, count, both), f"packet {packet}: line differs from the reference"
        assert longest_run(line, both) <= count, f"packet {packet}: a run of {longest_run(line, both)} reached the line"

        passed, error = await run_unstuffer(dut, line, gap=lambda: random.randint(0, 3))
        assert passed == bits, f"packet {packet}: round trip changed the data"
        assert not error, f"packet {packet}: un-stuffer reported an error on clean data"

        await pulse(dut, dut.st_new_packet)
        await pulse(dut, dut.un_end_packet)
