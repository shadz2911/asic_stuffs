# SPDX-License-Identifier: Apache-2.0
"""The protocol helper chain, end to end through real PIO programs.

SM0 sends a low-speed-USB-style packet through helper pin 8 (stuffer -> NRZI ->
line driver -> D+/D- on uio[4]/uio[5]); SM1 listens on the same two pins (line
receiver -> NRZI decoder -> un-stuffer -> pin 8) and pushes what it gets to its
RX FIFO. The bus model adds the pull resistors: D- pulled up, D+ pulled down.
"""

import random

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from test_uart_tx import ADDR_CTRL, ADDR_INSTR, reset_chip

HALF_PERIOD = 4
ADDR_FSTAT = 0x21
SM0, SM1 = 0x30, 0x40
CLKDIV, EXECCTRL, SHIFTCTRL, PINCTRL, START_PC = 2, 3, 4, 5, 6
HELPERCTRL, CRC_WIDTH, CRC_POLY = 0xB, 0xC, 0xD
TXF, RXF = 0, 1
FSTAT_SM0_RX_EMPTY = 1 << 8
FSTAT_SM1_RX_EMPTY = 1 << 9

DP, DM = 4, 5
BIT_PERIOD = 16  # clocks per bit: both programs spend 16 cycles per bit at clkdiv 1


def helper_ctrl(stuff_count=6, bit_period=BIT_PERIOD):
    # enable, NRZI on, low-speed, stuff after 6 ones only, D+ on uio[4]
    return (bit_period << 16) | (DP << 8) | (stuff_count << 3) | (1 << 2) | (1 << 1) | 1


def tx_program(nbits, with_crc=False):
    """SM0: OUT pin 8 (one bit per 16 cycles), then SET pin 9 for the EOP."""
    program = []
    if with_crc:
        program += [0xA06B, 0xE002]  # mov crc, ~null (start at all ones); set pins 0b10: CRC on
    loop = len(program) + 1
    program += [
        0xE020 | (nbits - 1),        # set x, nbits-1
        0x6E01,                      # out pins, 1 [14]
        0x0040 | loop,               # jmp x-- loop
        0xE003 if with_crc else 0xE001,  # set pins: EOP (pin 9), keeping CRC on
    ]
    if with_crc:
        program += [0xA0C4, 0x8020]  # mov isr, crc ; push
    return program


def rx_program(base, with_crc=False):
    """SM1: listen, then for each bit: wait for an event, stop on EOP, else IN pin 8."""
    program = []
    if with_crc:
        program += [0xA06B, 0xE003]  # mov crc, ~null ; set pins 0b11: CRC on, listen
    else:
        program += [0xE002]          # set pins 0b10: listen (pin 11)
    wait_at = base + len(program)
    done_at = wait_at + 4
    program += [
        0x20A1,                      # wait 1 pin 1 (pin 9: bit ready or EOP)
        0x00C0 | done_at,            # jmp pin done (jmp_pin = 10: EOP seen)
        0x4001,                      # in pins, 1 (pin 8: the bit)
        0x0000 | wait_at,            # jmp wait
    ]
    if with_crc:
        program += [0xA0C4, 0x8020]  # done: mov isr, crc ; push
    return program


async def bus(dut):
    """D+/D- as the wires see them: driven when uio_oe is set, otherwise the pulls (J for low speed)."""
    while True:
        await FallingEdge(dut.clk)
        oe = dut.uio_oe.value.to_unsigned()
        out = dut.uio_out.value.to_unsigned()
        dp = (out >> DP) & 1 if (oe >> DP) & 1 else 0
        dm = (out >> DM) & 1 if (oe >> DM) & 1 else 1
        dut.uio_in.value = (dp << DP) | (dm << DM) | 0x02


class WireMonitor:
    """Records the bus state (J, K, SE0) each clock while either pin is driven."""

    def __init__(self, dut):
        self.dut = dut
        self.states = []
        cocotb.start_soon(self._run())

    async def _run(self):
        while True:
            await FallingEdge(self.dut.clk)
            oe = self.dut.uio_oe.value.to_unsigned()
            out = self.dut.uio_out.value.to_unsigned()
            if (oe >> DP) & 1 or (oe >> DM) & 1:
                dp, dm = (out >> DP) & 1, (out >> DM) & 1
                self.states.append("SE0" if not dp and not dm else ("J" if dm else "K"))


async def setup(dut, data_bytes, with_crc=False, start_clock=True):
    host = await reset_chip(dut, HALF_PERIOD, start_clock=start_clock)
    if start_clock:
        cocotb.start_soon(bus(dut))
    nbits = 8 * len(data_bytes)
    tx = tx_program(nbits, with_crc)
    rx = rx_program(16, with_crc)
    for offset, word in enumerate(tx + [len(tx)]):  # ends in a jump to itself
        await host.write(ADDR_INSTR + offset, word)
    for offset, word in enumerate(rx + [16 + len(rx)]):
        await host.write(ADDR_INSTR + 16 + offset, word)

    # SM0: OUT pin 8, SET pins 9-10, shift right (LSB first), autopull 8
    await host.write(SM0 + PINCTRL, (2 << 26) | (1 << 20) | (9 << 5) | 8)
    await host.write(SM0 + SHIFTCTRL, (8 << 25) | (1 << 19) | (1 << 17))
    # SM1: IN pin 8, SET pins 10-11, jmp pin 10, shift right, autopush 8
    await host.write(SM1 + PINCTRL, (2 << 26) | (8 << 15) | (10 << 5))
    await host.write(SM1 + SHIFTCTRL, (8 << 20) | (1 << 18) | (1 << 16))
    await host.write(SM1 + EXECCTRL, (10 << 24) | 0x0001F000)
    await host.write(SM1 + START_PC, 16)
    for sm in (SM0, SM1):
        await host.write(sm + HELPERCTRL, helper_ctrl())
        await host.write(sm + CRC_WIDTH, 16)
        await host.write(sm + CRC_POLY, 0x8005)
    for byte in data_bytes:
        await host.write(SM0 + TXF, byte)
    return host


async def read_words(host, regs, empty_bit, count, polls=400):
    words = []
    for _ in range(polls):
        if len(words) == count:
            return words
        if not await host.read(ADDR_FSTAT) & empty_bit:
            words.append(await host.read(regs + RXF))
    assert False, f"got {len(words)} of {count} words: {[hex(w) for w in words]}"


def reference_crc(bits, width=16, poly=0x8005, init=0xFFFF):
    crc, mask = init, (1 << width) - 1
    for bit in bits:
        feedback = ((crc >> (width - 1)) & 1) ^ bit
        crc = ((crc << 1) ^ (poly if feedback else 0)) & mask
    return crc


def lsb_first_bits(data_bytes):
    return [(byte >> i) & 1 for byte in data_bytes for i in range(8)]


async def send_and_receive(dut, data_bytes, start_clock=True):
    host = await setup(dut, data_bytes, start_clock=start_clock)
    await host.write(ADDR_CTRL, 0x3)  # both SMs on: SM1 listens, SM0 sends
    words = await read_words(host, SM1, FSTAT_SM1_RX_EMPTY, len(data_bytes))
    return [word >> 24 for word in words]  # shifted right, so each byte lands in [31:24]


@cocotb.test()
async def test_loopback_with_stuffing(dut):
    # SYNC (0x80, sent LSB first) then bytes with runs of ones that need stuffing
    data = [0x80, 0xFF, 0x3C, 0xFF]
    assert await send_and_receive(dut, data) == data


@cocotb.test()
async def test_loopback_random_packets(dut):
    for run in range(4):
        data = [0x80] + [random.choice([0xFF, 0x7F, 0xFE, random.randrange(256)]) for _ in range(3)]
        assert await send_and_receive(dut, data, start_clock=run == 0) == data, f"packet {data}"


@cocotb.test()
async def test_wire_shows_stuffing_and_eop(dut):
    """On the wire: SYNC is KJKJKJKK, no more than 6 bit times without a transition,
    and the packet ends SE0 for 2 bits, J for 1, then the pins are released."""
    monitor = WireMonitor(dut)
    host = await setup(dut, [0x80, 0xFF, 0xFF, 0xFF])
    await host.write(ADDR_CTRL, 0x3)
    await read_words(host, SM1, FSTAT_SM1_RX_EMPTY, 4)
    await ClockCycles(dut.clk, 100)

    bits = monitor.states[::BIT_PERIOD]  # one sample per bit time, from the first driven clock
    assert "".join(s[0] for s in bits[:8]) == "KJKJKJKK", f"SYNC on the wire: {bits[:8]}"
    runs, current = [], 1
    for previous, state in zip(bits, bits[1:]):
        if state == previous and state != "SE0":
            current += 1
        else:
            runs.append(current)
            current = 1
    assert max(runs) <= 7, f"a run of {max(runs)} bit times without a transition reached the wire"
    assert monitor.states[-3 * BIT_PERIOD:] == ["SE0"] * (2 * BIT_PERIOD) + ["J"] * BIT_PERIOD, "EOP wasn't SE0 SE0 J"
    assert not (dut.uio_oe.value.to_unsigned() >> DP) & 3, "D+/D- still driven after the EOP"


@cocotb.test()
async def test_crc_matches_on_both_ends(dut):
    """CRC16 (poly 0x8005, start all ones) over the same 24 bits, on the sender and the receiver."""
    data = [0x80, 0xFF, 0x5A]
    host = await setup(dut, data, with_crc=True)
    await host.write(ADDR_CTRL, 0x3)
    received = await read_words(host, SM1, FSTAT_SM1_RX_EMPTY, len(data) + 1)
    sent_crc = (await read_words(host, SM0, FSTAT_SM0_RX_EMPTY, 1))[0]

    expected = reference_crc(lsb_first_bits(data))
    assert [w >> 24 for w in received[:3]] == data
    assert sent_crc == expected, f"sender CRC {sent_crc:#06x}, expected {expected:#06x}"
    assert received[3] == expected, f"receiver CRC {received[3]:#06x}, expected {expected:#06x}"


@cocotb.test()
async def test_helper_pins_read_zero_when_off(dut):
    """With HELPERCTRL left at 0, pins 8+ still read 0, as before the helpers existed."""
    host = await reset_chip(dut, HALF_PERIOD)
    program = [0xA000 | (1 << 5), 0x4020, 0x8020, 3]  # mov x, pins ; in x, 32 ; push ; jmp 3
    for offset, word in enumerate(program):
        await host.write(ADDR_INSTR + offset, word)
    await host.write(SM0 + PINCTRL, 8 << 15)  # IN base = pin 8
    await host.write(ADDR_CTRL, 0x1)
    # Bits 0-23 are pins 8-31; above that the IN mapping wraps round to the real pins 0-7
    assert (await read_words(host, SM0, FSTAT_SM0_RX_EMPTY, 1))[0] & 0x00FFFFFF == 0
