# SPDX-License-Identifier: Apache-2.0
"""PIO as a CAN transmitter (programs/can.pio) sharing a modelled bus with other nodes.

Pins and spec as in test_can.py. TxBus puts the chip's TXD on the wired-AND bus and
returns the bus level on RXD late, like a real transceiver. Listener is an independent
receiver: it decodes whatever is on the bus and ACKs it. Contender is another transmitter
that arbitrates by the spec's rule (3.2.1).
"""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from pio_source import load
from test_can import (ADDR_FSTAT, BIT_PERIOD, CRC_POLY, CRC_WIDTH, EXECCTRL, FSTAT_SM0_RX_EMPTY, HALF_PERIOD,
                      HELPERCTRL, PIN_RX, PIN_TX, PINCTRL, PINDIRS_INIT, RXF, SHIFTCTRL, SM0, CanBus, CanNode, Frame,
                      crc15, helper_ctrl, random_frame, stuff, to_bits, to_int)
from test_uart_tx import ADDR_CTRL, ADDR_INSTR, reset_chip

TXF, CLKDIV = 0, 2
PROGRAM_TICKS_PER_BIT = 50
LOOP_DELAY = 11                      # clks from TXD to RXD: 220 ns, near the 255 ns limit for a transceiver
MAX_BITS = 160                       # the longest frame, stuffed

PROGRAM = load("can.pio")["can_tx"]
EXECCTRL_TX = (10 << 24) | (PROGRAM["wrap"] << 12) | (PROGRAM["wrap_target"] << 7)  # JMP pin 10: bus idle
SHIFTCTRL_TX = 1 << 17                                            # autopull 32, OUT and IN left
PINCTRL_TX = (2 << 26) | (1 << 20) | (8 << 15) | (9 << 5) | 8     # SET pins 9-10, OUT pin 8, IN base 8

SENT, NO_ACK, LOST = "sent", "no ack", "lost"


class TxBus(CanBus):
    """CanBus with the chip on it. `level` is the bus; RXD follows it `delay` clks later."""

    def __init__(self, dut, delay=LOOP_DELAY):
        self.level, self.chip_level, self.delay = 1, 1, delay
        self.recessive = 0           # clks since the bus was last dominant
        self.chip_drove_rx = False
        self.stuck_rx = None         # force RXD: a broken transceiver
        super().__init__(dut)

    async def _run(self):
        history = [1] * self.delay
        while True:
            oe, out = self.dut.uio_oe.value.to_unsigned(), self.dut.uio_out.value.to_unsigned()
            self.chip_drove_rx |= bool((oe >> PIN_RX) & 1)
            self.chip_level = 0 if (oe >> PIN_TX) & 1 and not (out >> PIN_TX) & 1 else 1
            self.level = 0 if self.dominant or not self.chip_level else 1
            self.recessive = self.recessive + 1 if self.level else 0
            history.append(self.level)
            seen = history.pop(0)
            self.dut.uio_in.value = (seen if self.stuck_rx is None else self.stuck_rx) << PIN_RX
            await FallingEdge(self.dut.clk)


class Listener:
    """Receives every frame on the bus. `frames` holds what it decoded, or None for a stuff or CRC error."""

    def __init__(self, bus, period=BIT_PERIOD, ack=True):
        self.bus, self.period, self.ack = bus, period, ack
        self.frames, self.gaps, self.edges = [], [], []  # gaps: recessive clks before each SOF
        self.acked = []              # one per good frame: was the ACK slot dominant
        cocotb.start_soon(self._run())

    async def _clk(self):
        """One clk. Resynchronises on recessive -> dominant edges (10, rule 4)."""
        await FallingEdge(self.bus.dut.clk)
        level = self.bus.level
        self.phase = self.phase + 1 if self.phase + 1 < self.period else 0
        if level and not self.previous:
            self.edges.append(CanNode._now())
        if self.previous and not level:
            self.phase = 0
            self.edges.append(CanNode._now())
        self.recessive = self.recessive + 1 if level else 0
        self.previous = level

    async def _sample(self):
        await self._clk()
        while self.phase != self.period * 3 // 4:
            await self._clk()
        return self.bus.level

    async def _unstuffed(self):
        bit = await self._sample()
        if self.run == 5:
            if bit == self.last:
                raise ValueError("stuff error")
            self.last, self.run = bit, 1
            bit = await self._sample()
        self.run = self.run + 1 if bit == self.last else 1
        self.last = bit
        return bit

    async def _receive(self):
        self.last, self.run = None, 0
        bits = [await self._unstuffed() for _ in range(14)]
        extended = bits[13]
        bits += [await self._unstuffed() for _ in range(25 if extended else 5)]
        remote, dlc = bits[-7], to_int(bits[-4:])
        data = [await self._unstuffed() for _ in range(0 if remote else 8 * dlc)]
        crc = [await self._unstuffed() for _ in range(15)]
        if self.run == 5 and await self._sample() == self.last:
            raise ValueError("stuff error")
        if crc15(bits + data) != to_int(crc):
            raise ValueError("CRC error")
        assert await self._sample() == 1, "CRC delimiter is dominant"
        while self.phase != 0:
            await self._clk()
        if self.ack:
            self.bus.drive("ack", 0)
        self.acked.append(await self._sample() == 0)
        while self.phase != 0:
            await self._clk()
        self.bus.drive("ack", 1)
        for _ in range(8):
            assert await self._sample() == 1, "ACK delimiter or end of frame is dominant (3.2.1)"
        frame_id = to_int(bits[1:12] + (bits[14:32] if extended else []))
        return Frame(frame_id, bytes(to_int(data[i:i + 8]) for i in range(0, len(data), 8)), bool(extended),
                     bool(remote), dlc)

    async def _run(self):
        self.phase, self.previous, self.recessive = 0, 1, 0
        while True:
            while self.previous:
                gap = self.recessive
                await self._clk()
            self.gaps.append(gap)
            try:
                self.frames.append(await self._receive())
            except ValueError:
                self.frames.append(None)
                while self.recessive < 10 * self.period:
                    await self._clk()


class Contender(CanNode):
    """Another transmitter on the same bus."""

    async def contend(self, frame, start_at=None):
        """Sends SOF to the CRC, then leaves the rest to the listener. -> False if it lost arbitration.

        start_at: this many bit times after the bus last went recessive, or as soon as another
        node starts (3.2.5). Default: now.
        """
        if start_at is not None:
            could_join = False
            while self.bus.recessive < start_at * self.period and not (could_join and not self.bus.level):
                could_join = self.bus.recessive >= 10 * self.period
                await FallingEdge(self.bus.dut.clk)
        for level, _ in stuff(frame.bits()):
            self.bus.drive("contender", level)
            await ClockCycles(self.bus.dut.clk, self.period * 3 // 4, rising=False)
            if level and not self.bus.level:
                return False
            await ClockCycles(self.bus.dut.clk, self.period - self.period * 3 // 4, rising=False)
        self.bus.drive("contender", 1)
        return True


class TxMcu:
    """The MCU side: loads the program, packs frames into words, reads back the status."""

    def __init__(self, dut, host, bit_period, sample_point=0):
        self.dut, self.host, self.bit_period, self.sample_point = dut, host, bit_period, sample_point

    async def configure(self):
        for offset, word in enumerate(PROGRAM["words"]):
            await self.host.write(ADDR_INSTR + offset, 1 << 16 | word)  # SM0's memory only
        for register, value in [(CLKDIV, (self.bit_period // PROGRAM_TICKS_PER_BIT) << 16), (EXECCTRL, EXECCTRL_TX),
                                (SHIFTCTRL, SHIFTCTRL_TX), (PINCTRL, PINCTRL_TX), (PINDIRS_INIT, 1 << PIN_TX),
                                (HELPERCTRL, helper_ctrl(self.bit_period, self.sample_point)), (CRC_WIDTH, 15), (CRC_POLY, 0x4599)]:
            await self.host.write(SM0 + register, value)

    async def queue(self, frame):
        bits = frame.bits()[:-15]
        bits = to_bits(len(bits) - 1, 7) + bits
        bits += [0] * (-len(bits) % 32)
        for i in range(0, len(bits), 32):
            await self.host.write(SM0 + TXF, to_int(bits[i:i + 32]))

    async def status(self, wait_bits=4 * MAX_BITS):
        deadline = CanNode._now() + wait_bits * self.bit_period
        while await self.host.read(ADDR_FSTAT) & FSTAT_SM0_RX_EMPTY:
            assert CanNode._now() < deadline, "no status from the chip"
        word = await self.host.read(SM0 + RXF)
        if (word >> 5) & 1:
            return LOST
        return NO_ACK if (word >> (24 + PIN_RX)) & 1 else SENT

    async def send(self, frame):
        await self.queue(frame)
        return await self.status()


async def start(dut, bit_period=BIT_PERIOD, ack=True, delay=LOOP_DELAY, sample_point=0):
    host = await reset_chip(dut, HALF_PERIOD)
    bus = TxBus(dut, delay)
    listener = Listener(bus, bit_period, ack)
    mcu = TxMcu(dut, host, bit_period, sample_point)
    await mcu.configure()
    await host.write(ADDR_CTRL, 0x1)
    return bus, listener, mcu


async def busy(dut, bus):
    """Returns at the next start of frame."""
    while bus.level:
        await FallingEdge(dut.clk)


async def settle(dut, listener, count):
    """Waits for the listener to finish `count` frames."""
    for _ in range(2 * MAX_BITS):
        if len(listener.frames) >= count:
            return
        await ClockCycles(dut.clk, listener.period)
    raise AssertionError(f"only {len(listener.frames)} of {count} frames on the bus")


@cocotb.test()
@cocotb.parametrize(bit_period=[50, 100])
async def test_standard_frames_of_every_length(dut, bit_period):
    """11-bit IDs, 0 to 8 data bytes, at 1 Mbit/s and 500 kbit/s. Only TXD is ever driven."""
    bus, listener, mcu = await start(dut, bit_period)
    frames = [random_frame(length) for length in range(9)]
    for frame in frames:
        assert await mcu.send(frame) == SENT
    await settle(dut, listener, len(frames))
    assert listener.frames == frames
    assert not bus.chip_drove_rx


@cocotb.test()
async def test_extended_and_remote_frames(dut):
    """29-bit IDs (3.1) and remote frames (3.2.2)."""
    _, listener, mcu = await start(dut)
    frames = [random_frame(length, extended=True) for length in (0, 3, 8)]
    frames += [random_frame(dlc, extended, remote=True) for extended in (False, True) for dlc in (0, 8)]
    for frame in frames:
        assert await mcu.send(frame) == SENT
    await settle(dut, listener, len(frames))
    assert listener.frames == frames


@cocotb.test()
async def test_heavy_stuffing_and_exact_bit_times(dut):
    """Long runs of either level, and a CRC that needs a stuffed bit after it (6). Every edge is on the bit grid."""
    _, listener, mcu = await start(dut, ack=False)
    trailing = next(frame for frame in iter(lambda: random_frame(2), None) if stuff(frame.bits())[-1][1])
    frames = [Frame(0x000, bytes(8)), Frame(0x3FF, b"\xff" * 8), Frame(0x0F8, b"\x07\xc1\xf0\x7c\x1f"), trailing,
              Frame(0, bytes(8), extended=True)]
    for number, frame in enumerate(frames):
        listener.edges.clear()
        assert await mcu.send(frame) == NO_ACK
        await settle(dut, listener, number + 1)
        assert {round(edge - listener.edges[0]) % BIT_PERIOD for edge in listener.edges} == {0}
    assert listener.frames == frames


@cocotb.test()
async def test_stuffed_bit_as_the_next_word_is_pulled(dut):
    """Five 1s end exactly at each FIFO word boundary, so the OUT that needs a new word stalls. No word may be lost."""
    _, listener, mcu = await start(dut)
    frame = Frame(0x155, b"\x7c\x55\x55\x55\x7c\x55")
    assert await mcu.send(frame) == SENT
    await settle(dut, listener, 1)
    assert listener.frames == [frame]


@cocotb.test()
async def test_long_loop_delay_with_late_sampling(dut):
    """RXD is 31 clks behind TXD: too late for the default compare at 5/8, in time for 12/16."""
    _, listener, mcu = await start(dut, ack=False, delay=31, sample_point=12)
    frames = [random_frame(4), random_frame(8)]
    for frame in frames:
        assert await mcu.send(frame) == NO_ACK  # and not LOST
    await settle(dut, listener, 2)
    assert listener.frames == frames


@cocotb.test()
async def test_missing_ack_is_reported(dut):
    """No dominant bit in the ACK slot is an acknowledgment error (7.1)."""
    _, listener, mcu = await start(dut, ack=False)
    assert await mcu.send(random_frame(2)) == NO_ACK
    listener.ack = True
    assert await mcu.send(random_frame(2)) == SENT


@cocotb.test()
async def test_back_to_back_frames_keep_the_intermission(dut):
    """Queued frames start right after the 3 intermission bits, no earlier (3.2.5)."""
    _, listener, mcu = await start(dut)
    frames = [random_frame(length) for length in (1, 0, 2)]

    async def queue_all():
        for frame in frames:
            await mcu.queue(frame)

    cocotb.start_soon(queue_all())
    await settle(dut, listener, 3)
    assert listener.frames == frames
    for gap in listener.gaps[1:]:   # ACK delimiter + end of frame + intermission = 11 recessive bits
        assert 11 * BIT_PERIOD <= gap <= 11.5 * BIT_PERIOD, gap


# (chip's frame, the frame that beats it)
WINNERS = {
    "lower_id": (Frame(0x2A5, b"\x11"), Frame(0x2A4, b"\x22\x33")),
    "a_much_shorter_frame": (Frame(0x2A5, b"\x5a" * 8), Frame(0x2A4)),
    "last_bits_after_stuffing": (Frame(0x001, b"\x11"), Frame(0x000, b"\x22")),
    "data_beats_remote": (Frame(0x123, remote=True, dlc=1), Frame(0x123, b"\x44")),
    "standard_beats_extended": (Frame(0x123 << 18, b"\x11", extended=True), Frame(0x123, b"\x55")),
    "last_id_bit_of_extended": (Frame(0x0AAAAAA1, b"\x11", extended=True), Frame(0x0AAAAAA0, b"\x66", extended=True)),
}


async def collide(dut, bus, mcu, chip_frame, other_frame, start_at=11):
    """Both nodes wait for the same frame to end, then start. -> (chip's status, did the contender win)"""
    contender = Contender(bus)
    blocker = cocotb.start_soon(contender.contend(Frame(0x7E, b"\x00")))
    await busy(dut, bus)
    await mcu.queue(chip_frame)
    await blocker
    race = cocotb.start_soon(contender.contend(other_frame, start_at))
    status = await mcu.status()
    return status, await race


@cocotb.test()
@cocotb.parametrize(case=list(WINNERS), start_at=[10.9, 11.1, 12])
async def test_losing_arbitration(dut, case, start_at):
    """The winner's frame is undamaged, the chip reports the loss, and a retry works (3.2.1).

    The contender starts just before the chip, or (12) joins the chip's own start of frame.
    """
    bus, listener, mcu = await start(dut)
    ours, theirs = WINNERS[case]
    status, contender_won = await collide(dut, bus, mcu, ours, theirs, start_at)
    assert (status, contender_won) == (LOST, True)
    await settle(dut, listener, 2)
    assert listener.frames[1] == theirs
    assert await mcu.send(ours) == SENT
    await settle(dut, listener, 3)
    assert listener.frames[2] == ours


@cocotb.test()
@cocotb.parametrize(start_at=[10, 10.5, 11, 12])
async def test_winning_arbitration(dut, start_at):
    """A lower-priority node starts first, even in the third intermission bit (10): the chip joins in and wins (3.2.5)."""
    bus, listener, mcu = await start(dut)
    ours, theirs = Frame(0x100, b"\xa5\x00\xff"), Frame(0x101, b"\x77")
    assert await collide(dut, bus, mcu, ours, theirs, start_at) == (SENT, False)
    await settle(dut, listener, 2)
    assert listener.frames[1] == ours


@cocotb.test()
async def test_waits_for_a_frame_in_progress(dut):
    """A frame queued mid-way through another node's frame leaves that frame alone and follows it."""
    bus, listener, mcu = await start(dut)
    theirs, ours = Frame(0x7E, b"\xff" * 8), Frame(0x001, b"\x01")
    cocotb.start_soon(Contender(bus).contend(theirs))
    await busy(dut, bus)
    assert await mcu.send(ours) == SENT
    await settle(dut, listener, 2)
    assert listener.frames == [theirs, ours]


@cocotb.test()
async def test_bit_error_silences_the_chip(dut):
    """Sent dominant, saw recessive: RXD is stuck, so the chip stops driving within a bit and says so (7.1)."""
    bus, _, mcu = await start(dut)
    bus.stuck_rx = 1
    cocotb.start_soon(mcu.queue(Frame(0x000, bytes(8))))
    await busy(dut, bus)
    await ClockCycles(dut.clk, BIT_PERIOD)
    for _ in range(MAX_BITS * BIT_PERIOD):
        await FallingEdge(dut.clk)
        assert bus.chip_level == 1
    assert await mcu.status() == LOST
    bus.stuck_rx = None
    assert await mcu.send(random_frame(1)) == SENT
