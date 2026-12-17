# SPDX-License-Identifier: Apache-2.0
"""PIO as a PS/2 host (programs/ps2.pio), talking to a modelled keyboard.

Pins: DATA = uio[2], CLK = uio[3], open-drain with pull-ups. Timing is in clk
cycles for a 50 MHz chip clock. The keyboard follows the usual IBM PS/2 timing:
it drives CLK at 12.5 kHz (10-16.7 kHz allowed) and changes DATA while CLK is
high. For host -> device it waits for an inhibit of at least 100 us followed by
a request to send, clocks the bits in, samples DATA while CLK is high and ACKs
on the 11th clock. It checks the host never changes DATA while CLK is high
and never inhibits in the middle of a device frame. Commands: FF (reset: FA,
AA), ED (set LEDs: FA, then the LED byte: FA), EE (echo), and a parity error
gets FE (resend).
"""

import cocotb
from cocotb.triggers import ClockCycles, First
from cocotb.utils import get_sim_time

from pio_source import load
from test_uart_tx import ADDR_CTRL, ADDR_INSTR, reset_chip

HALF_PERIOD = 4
CLK_PERIOD_US = 10  # reset_chip's clock; only used to turn sim time into cycles
CYCLES_PER_US = 50
HALF = 40 * CYCLES_PER_US  # half a PS/2 clock period
QUARTER = 10 * CYCLES_PER_US  # DATA changes this long before CLK falls
POLL = 10

ADDR_FSTAT = 0x21
ADDR_OE_INVERT = 0x23
SM0 = 0x30
TXF, RXF, EXECCTRL, SHIFTCTRL, PINCTRL, PINS_INIT, PINDIRS_INIT = 0, 1, 3, 4, 5, 8, 9
FSTAT_SM0_RX_EMPTY = 1 << 8
PIN_DATA, PIN_CLK = 2, 3
LINES = (1 << PIN_DATA) | (1 << PIN_CLK)

PROGRAM = load("ps2.pio")["ps2"]
EXECCTRL_PS2 = (PIN_CLK << 24) | (PROGRAM["wrap"] << 12) | (PROGRAM["wrap_target"] << 7) | 1  # status: TX level < 1
SHIFTCTRL_PS2 = (11 << 20) | (1 << 19) | (1 << 18) | (1 << 16)  # shift right, autopush at 11
PINCTRL_PS2 = (2 << 26) | (1 << 20) | (PIN_DATA << 15) | (PIN_DATA << 5) | PIN_DATA
INHIBIT_STEPS = 187  # (187 + 1) * 32 cycles = 120 us


def parity(value):
    return bin(value).count("1") & 1


class Ps2Keyboard:
    """A PS/2 keyboard on open-drain CLK and DATA with pull-ups."""

    def __init__(self, dut):
        self.dut = dut
        self.clk_low = self.data_low = False  # what the keyboard pulls low
        self.outbox = []  # bytes to send to the host
        self.commands, self.inhibits = [], []
        self.leds, self.expect_leds = 0, False
        self.violations = self.interrupted = 0
        cocotb.start_soon(self._mirror())
        cocotb.start_soon(self._run())

    def _chip_pulls_low(self, pin):
        oe = self.dut.uio_oe.value.to_unsigned()
        out = self.dut.uio_out.value.to_unsigned()
        return bool((oe >> pin) & 1 and not (out >> pin) & 1)

    def data(self):
        return 0 if self._chip_pulls_low(PIN_DATA) or self.data_low else 1

    def clk(self):
        return 0 if self._chip_pulls_low(PIN_CLK) or self.clk_low else 1

    def _drive(self):
        self.dut.uio_in.value = (self.data() << PIN_DATA) | (self.clk() << PIN_CLK)

    async def _chip_changes(self):
        await First(self.dut.uio_oe.value_change, self.dut.uio_out.value_change)

    async def _mirror(self):
        """Keeps uio_in equal to the wired-AND of both sides."""
        while True:
            self._drive()
            await self._chip_changes()

    async def _wait(self, cycles):
        await ClockCycles(self.dut.clk, cycles)

    @staticmethod
    def _now():
        return get_sim_time("us") / CLK_PERIOD_US

    async def _pulse(self):
        """One CLK period from the falling edge: low for HALF, then high."""
        self.clk_low = True
        self._drive()
        await self._wait(HALF)
        self.clk_low = False
        self._drive()

    async def _send(self, byte):
        bits = [0] + [(byte >> i) & 1 for i in range(8)] + [1 ^ parity(byte), 1]
        for bit in bits:
            self.data_low = not bit
            self._drive()
            await self._wait(QUARTER)
            self.interrupted += self._chip_pulls_low(PIN_CLK)
            await self._pulse()
            await self._wait(HALF - QUARTER)
        self.data_low = False
        self._drive()

    async def _host_request(self):
        begin = self._now()
        while self._chip_pulls_low(PIN_CLK):
            await self._chip_changes()
        self.inhibits.append(self._now() - begin)
        if not self._chip_pulls_low(PIN_DATA):
            return  # an inhibit, not a request to send
        await self._wait(HALF)
        bits = []
        for _ in range(10):  # 8 data bits, parity, stop
            await self._pulse()
            await self._wait(QUARTER)
            bit = self.data()
            await self._wait(HALF - QUARTER)
            self.violations += self.data() != bit  # changed while CLK was high
            bits.append(bit)
        self.data_low = True  # ACK
        self._drive()
        await self._pulse()
        await self._wait(QUARTER)
        self.data_low = False
        self._drive()
        self._command(sum(b << i for i, b in enumerate(bits[:8])), bits[8], bits[9])

    def _command(self, byte, bit_parity, stop):
        self.violations += stop != 1
        if parity(byte) ^ bit_parity != 1:
            self.outbox.append(0xFE)  # resend
            return
        self.commands.append(byte)
        if self.expect_leds:
            self.leds, self.expect_leds = byte, False
            self.outbox.append(0xFA)
        elif byte == 0xFF:
            self.outbox += [0xFA, 0xAA]  # ACK, then self-test passed
        elif byte == 0xED:
            self.expect_leds = True
            self.outbox.append(0xFA)
        elif byte == 0xEE:
            self.outbox.append(0xEE)
        else:
            self.outbox.append(0xFA)

    async def _run(self):
        while True:
            if self._chip_pulls_low(PIN_CLK):
                await self._host_request()
            elif self.outbox:
                await self._wait(HALF)  # the bus has to be idle first
                if not self._chip_pulls_low(PIN_CLK):
                    await self._send(self.outbox.pop(0))
            else:
                await self._wait(POLL)


class Ps2Host:
    """The MCU side: frames in and out of the FIFOs, parity checked here."""

    def __init__(self, host):
        self.host = host

    async def _pop(self):
        while (await self.host.read(ADDR_FSTAT)) & FSTAT_SM0_RX_EMPTY:
            pass
        return await self.host.read(SM0 + RXF)

    async def queue(self, byte, parity_error=False):
        frame = byte | ((1 ^ parity(byte) ^ parity_error) << 8) | (1 << 9)  # data, odd parity, stop
        await self.host.write(SM0 + TXF, INHIBIT_STEPS | (frame << 16))

    async def ack(self):
        return (await self._pop()) >> 31  # 0 = the device acknowledged

    async def send(self, byte, parity_error=False):
        await self.queue(byte, parity_error)
        return await self.ack()

    async def receive(self):
        frame = (await self._pop()) >> 21
        data = (frame >> 1) & 0xFF
        assert frame & 1 == 0 and frame >> 10 == 1, f"framing {frame:011b}"
        assert parity(data) ^ ((frame >> 9) & 1) == 1, "odd parity"
        return data


async def start(dut):
    host = await reset_chip(dut, HALF_PERIOD)
    keyboard = Ps2Keyboard(dut)
    for offset, word in enumerate(PROGRAM["words"]):
        await host.write(ADDR_INSTR + offset, word)
    await host.write(SM0 + EXECCTRL, EXECCTRL_PS2)
    await host.write(SM0 + SHIFTCTRL, SHIFTCTRL_PS2)
    await host.write(SM0 + PINCTRL, PINCTRL_PS2)
    # In this order neither line is ever pulled low: pins_init is still all 1s
    # while the pindirs turn on, and OE_INVERT then releases them
    await host.write(SM0 + PINDIRS_INIT, LINES)
    await host.write(ADDR_OE_INVERT, LINES)
    await host.write(SM0 + PINS_INIT, 0)
    await host.write(ADDR_CTRL, 0x1)
    return Ps2Host(host), keyboard


def clean(keyboard):
    return keyboard.violations == 0 and keyboard.interrupted == 0


@cocotb.test()
async def test_receive_scan_codes(dut):
    """Make, break and extended scan codes arrive framed and with good parity."""
    ps2, keyboard = await start(dut)
    codes = [0x1C, 0xF0, 0x1C, 0xE0, 0x75, 0x00, 0xFF]
    keyboard.outbox += codes
    assert [await ps2.receive() for _ in codes] == codes
    assert clean(keyboard)


@cocotb.test()
async def test_reset_command(dut):
    """FF is acknowledged, then the keyboard answers FA and AA. The inhibit is at least 100 us."""
    ps2, keyboard = await start(dut)
    assert await ps2.send(0xFF) == 0
    assert [await ps2.receive(), await ps2.receive()] == [0xFA, 0xAA]
    assert keyboard.commands == [0xFF] and clean(keyboard)
    assert keyboard.inhibits and min(keyboard.inhibits) >= 100 * CYCLES_PER_US, keyboard.inhibits


@cocotb.test()
async def test_set_leds(dut):
    """ED then the LED byte: two commands back to back, each answered with FA."""
    ps2, keyboard = await start(dut)
    assert await ps2.send(0xED) == 0
    assert await ps2.receive() == 0xFA
    assert await ps2.send(0x05) == 0
    assert await ps2.receive() == 0xFA
    assert keyboard.leds == 0x05 and clean(keyboard)


@cocotb.test()
async def test_bad_parity_gets_resend(dut):
    """A command with bad parity gets FE, and the resent command works."""
    ps2, keyboard = await start(dut)
    assert await ps2.send(0xEE, parity_error=True) == 0
    assert await ps2.receive() == 0xFE
    assert keyboard.commands == []
    assert await ps2.send(0xEE) == 0
    assert await ps2.receive() == 0xEE
    assert clean(keyboard)


@cocotb.test()
async def test_command_waits_for_frame_in_progress(dut):
    """A command queued while the keyboard is sending goes out after that frame, not over it."""
    ps2, keyboard = await start(dut)
    keyboard.outbox.append(0x2A)
    while keyboard.clk() == 1:
        await ClockCycles(dut.clk, POLL)
    await ps2.queue(0xEE)
    assert await ps2.receive() == 0x2A
    assert await ps2.ack() == 0
    assert await ps2.receive() == 0xEE
    assert keyboard.commands == [0xEE] and clean(keyboard)
