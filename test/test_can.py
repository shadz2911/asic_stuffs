# SPDX-License-Identifier: Apache-2.0
"""PIO as a CAN receiver (programs/can.pio) on a modelled CAN bus.

Pins: TXD = uio[2], RXD = uio[3], to an external transceiver. Section numbers are
the Bosch CAN 2.0 specification, Part B.

CanBus is the wired-AND bus behind the transceiver: dominant (0) wins, and a
recessive edge can be made slow, as on a real bus. CanNode sends frames from its
own clock, so it can run fast or slow against the chip. Stuffing and the CRC-15
follow the spec's own description (6 and 3.2.1). The chip only listens here, so
the model also plays the node that ACKs.
"""

import random
from dataclasses import dataclass

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge
from cocotb.utils import get_sim_time

from pio_source import load
from test_uart_tx import ADDR_CTRL, ADDR_INSTR, reset_chip

HALF_PERIOD = 4
SIM_CLOCK_US = 10                    # reset_chip's clock; turns sim time into clk cycles
BIT_PERIOD = 50                      # 1 Mbit/s with a 50 MHz clk
RECEIVE_TIMEOUT_BITS = 400           # the longest frame plus idle is under 200 bits
WORD_GAP_BITS = 50                   # 32 bits plus their stuffed bits is under 40

ADDR_FSTAT = 0x21
SM0 = 0x30
RXF, EXECCTRL, SHIFTCTRL, PINCTRL, PINDIRS_INIT, HELPERCTRL, CRC_WIDTH, CRC_POLY = 1, 3, 4, 5, 9, 0xB, 0xC, 0xD
FSTAT_SM0_RX_EMPTY = 1 << 8
PIN_TX, PIN_RX = 2, 3                # RX is always TX + 1 (HELPERCTRL single-ended mode)

PROGRAM = load("can.pio")["can_rx"]
EXECCTRL_CAN = (10 << 24) | (PROGRAM["wrap"] << 12) | (PROGRAM["wrap_target"] << 7)  # JMP pin 10: bus idle
SHIFTCTRL_CAN = (7 << 25) | (1 << 19) | (1 << 16)  # pull threshold 7, OUT right, IN left, autopush 32
PINCTRL_CAN = (2 << 26) | (8 << 15) | (10 << 5)    # SET pins 10-11, IN base 8


def helper_ctrl(bit_period, sample_point=0):
    # enable, stuff after 5 bits of either level, single-ended, no NRZI
    return (bit_period << 16) | (sample_point << 12) | (PIN_TX << 8) | (1 << 7) | (1 << 6) | (5 << 3) | 1


def to_bits(value, width):
    return [(value >> i) & 1 for i in range(width - 1, -1, -1)]  # MSB first (3.2.1)


def to_int(bits):
    return int("".join(map(str, bits)) or "0", 2)


def crc15(bits):
    """The spec's pseudocode (3.2.1)."""
    crc = 0
    for bit in bits:
        crc_next = bit ^ (crc >> 14)
        crc = (crc << 1) & 0x7FFF
        if crc_next:
            crc ^= 0x4599
    return crc


def stuff(bits):
    """-> [(level, is a stuffed bit)]: a complement after 5 equal bits, stuffed bits included (6)."""
    out, run = [], 0
    for bit in bits:
        run = run + 1 if out and out[-1][0] == bit else 1
        out.append((bit, False))
        if run == 5:
            out.append((1 - bit, True))
            run = 1
    return out


@dataclass(frozen=True)
class Frame:
    id: int
    data: bytes = b""
    extended: bool = False
    remote: bool = False
    dlc: int = None  # len(data) unless given

    def __post_init__(self):
        if self.dlc is None:
            object.__setattr__(self, "dlc", len(self.data))

    def bits(self):
        """SOF to the end of the CRC, before stuffing."""
        if self.extended:  # SOF, base ID, SRR, IDE, extended ID, RTR, r1, r0
            bits = [0] + to_bits(self.id >> 18, 11) + [1, 1] + to_bits(self.id & 0x3FFFF, 18) + [int(self.remote), 0, 0]
        else:              # SOF, ID, RTR, IDE, r0
            bits = [0] + to_bits(self.id, 11) + [int(self.remote), 0, 0]
        bits += to_bits(self.dlc, 4)
        for byte in self.data:
            bits += to_bits(byte, 8)
        return bits + to_bits(crc15(bits), 15)


def random_frame(length=None, extended=False, remote=False):
    # an ID may not start with 7 recessive bits (3.2.1), so keep the top bit 0
    frame_id = random.getrandbits(28 if extended else 10)
    length = random.randint(0, 8) if length is None else length
    if remote:
        return Frame(frame_id, extended=extended, remote=True, dlc=length)
    return Frame(frame_id, random.randbytes(length), extended)


class CanBus:
    """The bus level as RXD sees it. slow_rise delays every dominant -> recessive edge by that many clks."""

    def __init__(self, dut, slow_rise=0):
        self.dut, self.slow_rise = dut, slow_rise
        self.dominant = set()        # who is driving the bus dominant
        self.chip_drove = False      # the chip drove the bus dominant, or drove its own RX pin
        cocotb.start_soon(self._run())

    def drive(self, who, level):
        (self.dominant.discard if level else self.dominant.add)(who)

    async def _run(self):
        recessive_for = self.slow_rise
        while True:
            recessive_for = 0 if self.dominant else recessive_for + 1
            self.dut.uio_in.value = int(recessive_for > self.slow_rise) << PIN_RX
            oe, out = self.dut.uio_oe.value.to_unsigned(), self.dut.uio_out.value.to_unsigned()
            self.chip_drove |= bool((oe >> PIN_RX) & 1 or ((oe >> PIN_TX) & 1 and not (out >> PIN_TX) & 1))
            await FallingEdge(self.dut.clk)


class CanNode:
    """Sends frames. `period` is its bit time in chip clks and needn't be a whole number."""

    def __init__(self, bus, period=BIT_PERIOD):
        self.bus, self.period = bus, period
        self.time = self._now()

    @staticmethod
    def _now():
        return get_sim_time("us") / SIM_CLOCK_US

    async def bits(self, levels, who="sender"):
        for level in levels:
            self.bus.drive(who, level)
            self.time += self.period
            await ClockCycles(self.bus.dut.clk, max(1, round(self.time - self._now())), rising=False)
        self.bus.drive(who, 1)

    async def idle(self, count):
        self.time = max(self.time, self._now())
        await self.bits([1] * count)

    async def send(self, frame, intermission=3, cut_at=None, bad_crc=False):
        """One frame, ACKed by another node, then the intermission.

        cut_at: another node starts an error flag at this bit (3.2.3).
        bad_crc: the last CRC bit is wrong, so nobody ACKs.
        """
        self.time = max(self.time, self._now())
        bits = frame.bits()
        bits[-1] ^= bad_crc
        levels = [level for level, _ in stuff(bits)]
        if cut_at is not None:
            await self.bits(levels[:cut_at])
            await self.bits([0] * 6 + [1] * 8, who="error flag")
        else:
            await self.bits(levels + [1])                        # CRC delimiter
            await self.bits([int(bad_crc)], who="receiver")      # ACK slot
            await self.bits([1] * 8)                             # ACK delimiter, end of frame
        await self.bits([1] * intermission)

    async def send_all(self, frames, **kwargs):
        for frame in frames:
            await self.send(frame, **kwargs)


class CanMcu:
    """The MCU side: loads the program into one SM and turns its words back into frames."""

    def __init__(self, dut, host, bit_period, sm=0, ack=False, sample_point=0):
        self.dut, self.host, self.bit_period, self.ack = dut, host, bit_period, ack
        self.sample_point = sample_point
        self.base, self.rx_empty, self.memory = SM0 + 0x10 * sm, FSTAT_SM0_RX_EMPTY << sm, 1 << (16 + sm)
        self.buffer, self.last_word, self.lost, self.last_status = [], 0, False, None

    async def configure(self):
        for offset, word in enumerate(PROGRAM["words"]):
            await self.host.write(ADDR_INSTR + offset, self.memory | word)  # this SM's memory only
        for register, value in [(EXECCTRL, EXECCTRL_CAN), (SHIFTCTRL, SHIFTCTRL_CAN), (PINCTRL, PINCTRL_CAN),
                                (HELPERCTRL, helper_ctrl(self.bit_period, self.sample_point) | self.ack << 11),
                                (CRC_WIDTH, 15), (CRC_POLY, 0x4599)]:
            await self.host.write(self.base + register, value)

    async def enable(self):
        await self.host.write(ADDR_CTRL, 0x1)

    def _parse(self):
        """-> (words used, frame) from the front of the buffer. (0, None): not all here yet. (1, None): not a frame."""
        words = self.buffer
        if not words:
            return 0, None
        extended = (words[0] >> 18) & 1
        if len(words) < 1 + extended:
            return 0, None
        control = words[extended] & 0x7F                        # RTR, IDE or r1, r0, DLC
        remote, dlc = bool(control >> 6), control & 0xF
        full, rest = divmod((0 if remote else 8 * dlc) + 15, 32)
        used = 1 + extended + full + 2                          # the partial body word, then the status
        if len(words) < used:
            return 0, None
        header = to_bits(words[0], 32) + to_bits(words[1], 7) if extended else to_bits(words[0], 19)
        body = [bit for word in words[1 + extended:-2 + used] for bit in to_bits(word, 32)]
        body += to_bits(words[used - 2] & ((1 << rest) - 1), rest)
        # The words of a cut-off frame can run into the next frame's and still end in a good
        # status, so the MCU always checks the CRC itself as well.
        good_crc = crc15(header + body[:-15]) == to_int(body[-15:])
        self.last_status = words[used - 1]
        if self.last_status != 0 or not good_crc:
            return 1, None
        frame_id = to_int(header[1:12] + (header[14:32] if extended else []))
        data = bytes(to_int(body[i:i + 8]) for i in range(0, len(body) - 15, 8))
        return used, Frame(frame_id, data, bool(extended), remote, dlc)

    async def receive(self):
        """The next frame, or None if one was cut off or failed the chip's CRC check."""
        deadline = CanNode._now() + RECEIVE_TIMEOUT_BITS * self.bit_period
        while CanNode._now() < deadline:
            used, frame = self._parse()
            if not used and self.buffer and CanNode._now() - self.last_word > WORD_GAP_BITS * self.bit_period:
                used = 1  # the rest isn't coming
            if used:
                del self.buffer[:used]
                was_lost, self.lost = self.lost, frame is None
                if frame or not was_lost:
                    return frame
            elif not await self.host.read(ADDR_FSTAT) & self.rx_empty:
                self.buffer.append(await self.host.read(self.base + RXF))
                self.last_word = CanNode._now()
        raise AssertionError(f"no frame from the chip; words left over: {[hex(word) for word in self.buffer]}")

    async def receive_all(self, count):
        return [await self.receive() for _ in range(count)]


async def start(dut, bit_period=BIT_PERIOD, sender_period=None, slow_rise=0, sample_point=0):
    """-> (bus, sender, mcu), with the chip listening on an idle bus."""
    host = await reset_chip(dut, HALF_PERIOD)
    bus = CanBus(dut, slow_rise)
    mcu = CanMcu(dut, host, bit_period, sample_point=sample_point)
    await mcu.configure()
    await mcu.enable()
    sender = CanNode(bus, sender_period or bit_period)
    await sender.idle(12)
    return bus, sender, mcu


async def check(dut, frames, intermission=3, **setup):
    bus, sender, mcu = await start(dut, **setup)
    cocotb.start_soon(sender.send_all(frames, intermission=intermission))
    for number, frame in enumerate(frames):
        assert await mcu.receive() == frame, f"frame {number}"
    assert not bus.chip_drove


@cocotb.test()
@cocotb.parametrize(bit_period=[50, 100])
async def test_standard_frames_of_every_length(dut, bit_period):
    """11-bit IDs, 0 to 8 data bytes, back to back at 1 Mbit/s and 500 kbit/s."""
    await check(dut, [random_frame(length) for length in range(9)], bit_period=bit_period)


@cocotb.test()
async def test_extended_frames(dut):
    """29-bit IDs, mixed with standard frames on the same bus (3.1)."""
    frames = [random_frame(length, extended=True) for length in (0, 1, 5, 8)]
    await check(dut, frames + [random_frame(3), random_frame(2, extended=True)])


@cocotb.test()
async def test_remote_frames_have_no_data(dut):
    """The DLC of a remote frame is not the length of anything in it (3.2.2)."""
    frames = [random_frame(dlc, extended, remote=True) for extended in (False, True) for dlc in (0, 1, 8)]
    await check(dut, frames + [random_frame(4)])


@cocotb.test()
async def test_heavy_stuffing(dut):
    """Long runs of either level, and a CRC whose last five bits need a stuffed bit after them (6)."""
    trailing = next(frame for frame in iter(lambda: random_frame(2), None) if stuff(frame.bits())[-1][1])
    await check(dut, [Frame(0x000, bytes(8)), Frame(0x3FF, b"\xff" * 8), Frame(0x0F8, b"\x07\xc1\xf0\x7c\x1f"),
                      trailing, Frame(0, bytes(8), extended=True), random_frame(1)])


@cocotb.test()
async def test_earliest_start_of_frame(dut):
    """A dominant third intermission bit is a start of frame (3.2.5): only 10 recessive bits after the ACK.

    The sender runs fast, so those 10 bits are shorter than 10 of the chip's.
    """
    await check(dut, [random_frame() for _ in range(5)], intermission=2, sender_period=49.25)


@cocotb.test()
@cocotb.parametrize(sender_period=[49.25, 50.75])
async def test_sender_clock_off_by_1_5_percent(dut, sender_period):
    """The spec's oscillator limit is 1.58% (9). Resync on recessive -> dominant edges keeps up."""
    await check(dut, [Frame(0x2AA, b"\xff" * 8), Frame(0, bytes(8)), random_frame(8)], sender_period=sender_period)


@cocotb.test()
async def test_slow_recessive_edges(dut):
    """Dominant -> recessive edges arrive late on a real bus, so they mustn't be used for resync (10, rule 4)."""
    await check(dut, [Frame(0x3FF, b"\xff" * 8), Frame(0x155, b"\x55" * 8), random_frame(8)],
                sender_period=49.25, slow_rise=22)


@cocotb.test()
@cocotb.parametrize(sender_period=[49.25, 50.75])
async def test_sampling_at_75_percent(dut, sender_period):
    """Recessive edges 32 clks late: a mid-bit sample (25) would miss them, 12/16 (37) doesn't. Clocks still 1.5% off."""
    await check(dut, [Frame(0x3FF, b"\xff" * 8), Frame(0x155, b"\x55" * 8), random_frame(8)],
                sender_period=sender_period, slow_rise=32 if sender_period < 50 else 0, sample_point=12)


@cocotb.test()
@cocotb.parametrize(cut_at=[8, 25, 60])
async def test_error_frame_then_retransmission(dut, cut_at):
    """A frame cut off by an error flag is reported as bad, and its retransmission isn't missed."""
    bus, sender, mcu = await start(dut)
    frame = random_frame(8)

    async def traffic():
        await sender.send(frame, cut_at=cut_at)
        await sender.send(frame)

    cocotb.start_soon(traffic())
    assert await mcu.receive_all(2) == [None, frame]
    assert not bus.chip_drove


@cocotb.test()
async def test_bad_crc_is_rejected(dut):
    """One wrong CRC bit: the chip's CRC register isn't 0. The next frame is fine."""
    _, sender, mcu = await start(dut)
    frame = random_frame(4)

    async def traffic():
        await sender.send(frame, bad_crc=True)
        await sender.send(frame)

    cocotb.start_soon(traffic())
    assert await mcu.receive() is None
    assert mcu.last_status != 0  # the chip noticed, not just the MCU
    assert await mcu.receive() == frame


@cocotb.test()
async def test_illegal_dlc_is_rejected(dut):
    """A DLC above 8 isn't legal (3.2.1). It mustn't be taken for good data or block the next frame."""
    _, sender, mcu = await start(dut)
    good = random_frame(8)
    cocotb.start_soon(sender.send_all([Frame(0x123, bytes(range(8)), dlc=12), good]))
    assert await mcu.receive_all(2) == [None, good]


@cocotb.test()
async def test_joining_mid_frame_waits_for_idle(dut):
    """Enabled in the middle of a frame, the chip ignores the rest of it and receives the next one."""
    host = await reset_chip(dut, HALF_PERIOD)
    bus = CanBus(dut)
    mcu = CanMcu(dut, host, BIT_PERIOD)
    await mcu.configure()
    sender = CanNode(bus)
    good = random_frame(3)
    cocotb.start_soon(sender.send_all([Frame(0x155, b"\xf0" * 8), good]))
    await ClockCycles(dut.clk, 40 * BIT_PERIOD)
    await mcu.enable()
    assert await mcu.receive() == good
