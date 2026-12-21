# SPDX-License-Identifier: Apache-2.0
"""A complete CAN node: the hardware ACK, and sending and receiving at the same time.

Bus model, pins and spec as in test_can_send.py. In the full-node tests SM0 runs can_tx
and SM1 runs can_rx, each from its own instruction memory (INSTR write bits 17:16).
"""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, Lock

from test_can import BIT_PERIOD, HALF_PERIOD, CanMcu, Frame, random_frame, stuff
from test_can_send import LOOP_DELAY, LOST, NO_ACK, SENT, WINNERS, Contender, Listener, TxBus, TxMcu, collide, settle
from test_uart_tx import ADDR_CTRL, reset_chip

ACKED = [1, 0] + [1] * 8             # CRC delimiter, ACK slot, ACK delimiter, end of frame
NOT_ACKED = [1] * 10


class Sender(Contender):
    async def send(self, frame, bad_crc=False):
        """Sends a frame and returns the 10 bits after the CRC as this node samples them."""
        await self.wait_bits(12)
        if bad_crc:
            levels = [level for level, _ in stuff(frame.bits()[:-1] + [1 - frame.bits()[-1]])]
            for level in levels:
                self.bus.drive("contender", level)
                await self.wait_bits(1)
            self.bus.drive("contender", 1)
        else:
            assert await self.contend(frame)
        return await self.tail()

    async def tail(self):
        levels = []
        for _ in range(10):
            await ClockCycles(self.bus.dut.clk, self.period * 3 // 4, rising=False)
            levels.append(self.bus.level)
            await ClockCycles(self.bus.dut.clk, self.period - self.period * 3 // 4, rising=False)
        return levels

    async def wait_bits(self, count):
        await ClockCycles(self.bus.dut.clk, count * self.period, rising=False)


async def start_receiver(dut, bit_period=BIT_PERIOD, sender_period=None, sample_point=0):
    """SM0 receives and ACKs. -> (bus, sender, mcu)"""
    host = await reset_chip(dut, HALF_PERIOD)
    bus = TxBus(dut)
    mcu = CanMcu(dut, host, bit_period, ack=True, sample_point=sample_point)
    await mcu.configure()
    await mcu.enable()
    return bus, Sender(bus, sender_period or bit_period), mcu


def one_at_a_time(access, lock):
    async def locked(*args):
        async with lock:
            return await access(*args)
    return locked


async def start_node(dut, load_sm0_first):
    """SM0 sends, SM1 receives and ACKs. Loading one SM must leave the other's memory alone, in either order."""
    host = await reset_chip(dut, HALF_PERIOD)
    lock = Lock()  # a test may serve both SMs at once, but there's one SPI bus
    host.read, host.write = one_at_a_time(host.read, lock), one_at_a_time(host.write, lock)
    bus = TxBus(dut)
    rx, tx = CanMcu(dut, host, BIT_PERIOD, sm=1, ack=True), TxMcu(dut, host, BIT_PERIOD)
    for mcu in (tx, rx) if load_sm0_first else (rx, tx):
        await mcu.configure()
    await host.write(ADDR_CTRL, 0x3)
    return bus, tx, rx


@cocotb.test()
@cocotb.parametrize(bit_period=[50, 100])
async def test_good_frames_are_acked(dut, bit_period):
    """One dominant bit, in the ACK slot and nowhere else (3.2.1)."""
    bus, sender, mcu = await start_receiver(dut, bit_period)
    for frame in [random_frame(0), random_frame(8), random_frame(3, extended=True), random_frame(4, remote=True)]:
        received = cocotb.start_soon(mcu.receive())
        assert await sender.send(frame) == ACKED
        assert await received == frame
    assert not bus.chip_drove_rx


@cocotb.test()
async def test_ack_after_a_trailing_stuffed_bit(dut):
    """The last five CRC bits can need a stuffed bit (6), which puts the ACK slot one bit later."""
    _, sender, mcu = await start_receiver(dut)
    for trailing in (True, False, True):
        frame = next(frame for frame in iter(lambda: random_frame(2), None) if stuff(frame.bits())[-1][1] == trailing)
        received = cocotb.start_soon(mcu.receive())
        assert await sender.send(frame) == ACKED
        assert await received == frame


@cocotb.test()
@cocotb.parametrize(sender_period=[197, 203])
async def test_ack_with_the_sender_clock_off_by_1_5_percent(dut, sender_period):
    """The ACK is timed from the received bits, so the sender still samples it in the right place (9)."""
    _, sender, _ = await start_receiver(dut, 200, sender_period)
    assert await sender.send(Frame(0x2AA, b"\xff" * 4)) == ACKED


@cocotb.test()
@cocotb.parametrize(sample_point=[0, 6, 13])
async def test_ack_starts_on_time_at_any_sample_point(dut, sample_point):
    """The ACK begins one bit after the CRC, late only by the way in (transceiver, synchroniser)."""
    bus, sender, mcu = await start_receiver(dut, 100, sample_point=sample_point)
    received = cocotb.start_soon(mcu.receive())
    await sender.wait_bits(12)
    frame = Frame(0x155, b"\x0f")
    assert await sender.contend(frame)
    clks = 0
    while bus.level:
        await FallingEdge(dut.clk)
        clks += 1
    assert LOOP_DELAY <= clks - 100 <= LOOP_DELAY + 6, clks
    assert await received == frame


@cocotb.test()
async def test_bad_frames_are_not_acked(dut):
    """A wrong CRC bit or an illegal DLC: no ACK (3.2.1). The next good frame still gets one."""
    _, sender, mcu = await start_receiver(dut)
    received = cocotb.start_soon(mcu.receive_all(2))
    assert await sender.send(random_frame(4), bad_crc=True) == NOT_ACKED
    good = random_frame(4)
    assert await sender.send(good) == ACKED
    assert await received == [None, good]
    assert await sender.send(Frame(0x123, bytes(range(8)), dlc=12)) == NOT_ACKED


@cocotb.test()
async def test_overrun_is_not_acked(dut):
    """The MCU isn't reading, so the second frame doesn't fit in the RX FIFO. Its sender has to know."""
    _, sender, _ = await start_receiver(dut)
    assert await sender.send(random_frame(1)) == ACKED
    assert await sender.send(random_frame(1)) == NOT_ACKED


@cocotb.test()
async def test_node_does_not_ack_its_own_frame(dut):
    """SM1 receives what SM0 sends, but only another node may ACK it (3.2.1)."""
    bus, tx, rx = await start_node(dut, load_sm0_first=False)
    listener = Listener(bus, ack=False)
    for status in (NO_ACK, SENT):
        frame = random_frame(3)
        await tx.queue(frame)
        assert await rx.receive() == frame
        assert await tx.status() == status
        listener.ack = True


@cocotb.test()
@cocotb.parametrize(case=["lower_id", "a_much_shorter_frame", "data_beats_remote", "last_id_bit_of_extended"])
async def test_node_receives_and_acks_the_frame_it_lost_to(dut, case):
    """After losing arbitration the chip is a receiver of that same frame (3.2.1), and its own goes out next."""
    bus, tx, rx = await start_node(dut, load_sm0_first=True)
    ours, theirs = WINNERS[case]
    listener = Listener(bus, ack=False)
    received = cocotb.start_soon(rx.receive_all(2))
    status, contender_won = await collide(dut, bus, tx, ours, theirs)
    assert (status, contender_won) == (LOST, True)
    assert (await received)[1] == theirs
    assert listener.acked == [True, True]
    listener.ack = True
    await tx.queue(ours)
    assert await rx.receive() == ours
    assert await tx.status() == SENT
    await settle(dut, listener, 3)
    assert listener.frames[1:] == [theirs, ours]
