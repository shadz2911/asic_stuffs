# SPDX-License-Identifier: Apache-2.0
"""Four state machines: SM2 and SM3 next to SM0 and SM1.

Covers what changed when the chip went from two SMs to four: the per-SM memory
select in INSTR data bits [19:16], the 4-bit CTRL, the RP2040 FSTAT layout, the
SM2/SM3 register blocks at 0x50 and 0x60, IRQ relative numbering modulo 4
(RP2040 3.4.7), and pin priority when several SMs drive one pin.
"""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from test_uart_tx import ADDR_CTRL, ADDR_INSTR, reset_chip

HALF_PERIOD = 4
ADDR_FSTAT, ADDR_IRQ = 0x21, 0x22
TXF, RXF, CLKDIV, EXECCTRL, SHIFTCTRL, PINCTRL, START_PC = 0, 1, 2, 3, 4, 5, 6
PINS_INIT, PINDIRS_INIT, INSTR, HELPERCTRL, CRC_WIDTH, CRC_POLY = 8, 9, 0xA, 0xB, 0xC, 0xD
EXECCTRL_NO_WRAP = 0x0001F000
PINCTRL_SET_PIN_0 = 1 << 26
ALL = 0b1111


def regs(sm):
    return 0x30 + 0x10 * sm


def only(sm):
    """INSTR data bits that send a write to this SM's memory alone."""
    return 1 << (16 + sm)


def set_x(value):
    return 0xE020 | value


def set_pins(level):
    return 0xE000 | level


def set_pindirs(level):
    return 0xE080 | level


def irq_set_rel(index):
    return 0xC010 | index


MOV_ISR_X, MOV_ISR_OSR, PUSH, PULL = 0xA0C1, 0xA0C7, 0x8020, 0x80A0


def push_once(value):
    """Pushes `value` once, then jumps to itself."""
    return [set_x(value), MOV_ISR_X, PUSH, 3]


def push_forever(value):
    return [set_x(value), MOV_ISR_X, PUSH, 0]


async def load(host, words, select=0, base=0):
    for offset, word in enumerate(words):
        await host.write(ADDR_INSTR + base + offset, select | word)


async def start(dut):
    host = await reset_chip(dut, HALF_PERIOD)
    for sm in range(4):
        await host.write(regs(sm) + EXECCTRL, EXECCTRL_NO_WRAP)
        await host.write(regs(sm) + PINCTRL, PINCTRL_SET_PIN_0)
        await host.write(regs(sm) + PINS_INIT, 0)
    return host


async def read_each(host):
    return [await host.read(regs(sm) + RXF) for sm in range(4)]


async def run_once(dut, host):
    """Enables all four SMs long enough for push_once, then disables them again."""
    await host.write(ADDR_CTRL, ALL)
    await ClockCycles(dut.clk, 50)
    await host.write(ADDR_CTRL, 0)
    return await read_each(host)


@cocotb.test()
async def test_each_sm_runs_its_own_memory(dut):
    host = await start(dut)
    for sm in range(4):
        await load(host, push_once(4 + sm), only(sm))
    assert await run_once(dut, host) == [4, 5, 6, 7]


@cocotb.test()
async def test_memory_select_with_several_bits_and_with_none(dut):
    host = await start(dut)
    for sm in range(4):
        await load(host, push_once(4 + sm), only(sm))
    await load(host, [set_x(9)], only(0) | only(1))
    assert await run_once(dut, host) == [9, 9, 6, 7]
    await load(host, [set_x(10)], only(2) | only(3))
    assert await run_once(dut, host) == [9, 9, 10, 10]
    await load(host, [set_x(11)], only(1) | only(3))
    assert await run_once(dut, host) == [9, 11, 10, 11]
    await load(host, [set_x(12)])  # no select bits: every memory
    assert await run_once(dut, host) == [12, 12, 12, 12]


@cocotb.test()
async def test_ctrl_enables_each_sm_on_its_own(dut):
    host = await start(dut)
    for sm in range(4):
        await load(host, push_once(4 + sm), only(sm))
    for sm in range(4):
        await host.write(ADDR_CTRL, 1 << sm)
        assert await host.read(ADDR_CTRL) == 1 << sm
        await ClockCycles(dut.clk, 50)
        got = await read_each(host)
        assert got == [4 + sm if s == sm else 0 for s in range(4)], f"CTRL = {1 << sm:#06b}: {got}"
    await host.write(ADDR_CTRL, 0xFFFF_FFFF)
    assert await host.read(ADDR_CTRL) == ALL


@cocotb.test()
async def test_fstat_has_four_bits_per_field(dut):
    host = await start(dut)
    assert await host.read(ADDR_FSTAT) == 0x0F00_0F00  # every FIFO empty
    for sm in range(4):
        await load(host, push_forever(sm), only(sm))
    await host.write(ADDR_CTRL, 1 << 2)
    await ClockCycles(dut.clk, 50)
    for _ in range(4):
        await host.write(regs(3) + TXF, 0x1234)  # SM3 is disabled, so nothing pulls
    # RX full = SM2, RX empty = SM0/1/3, TX full = SM3, TX empty = SM0/1/2
    assert await host.read(ADDR_FSTAT) == (0b0111 << 24) | (0b1000 << 16) | (0b1011 << 8) | 0b0100


@cocotb.test()
async def test_txf_and_rxf_of_sm2_and_sm3(dut):
    host = await start(dut)
    await load(host, [PULL, MOV_ISR_OSR, PUSH, 0], only(2) | only(3))
    await host.write(ADDR_CTRL, 0b1100)
    for word in (0xDEAD_BEEF, 0x0123_4567):
        await host.write(regs(2) + TXF, word)
        await host.write(regs(3) + TXF, ~word & 0xFFFF_FFFF)
        await ClockCycles(dut.clk, 20)
        assert await host.read(regs(2) + RXF) == word
        assert await host.read(regs(3) + RXF) == ~word & 0xFFFF_FFFF


@cocotb.test()
async def test_forced_instruction_on_sm2_and_sm3(dut):
    host = await start(dut)
    await load(host, [PULL, MOV_ISR_X, PUSH, 0], only(2) | only(3))  # stalls on PULL
    await host.write(ADDR_CTRL, 0b1100)
    await host.write(regs(2) + INSTR, set_x(21))
    await host.write(regs(3) + INSTR, set_x(22))
    for sm in (2, 3):
        await host.write(regs(sm) + TXF, 0)
    await ClockCycles(dut.clk, 20)
    assert [await host.read(regs(sm) + RXF) for sm in (2, 3)] == [21, 22]


@cocotb.test()
async def test_sm2_and_sm3_config_registers(dut):
    host = await start(dut)
    widths = {CLKDIV: 32, EXECCTRL: 32, SHIFTCTRL: 32, PINCTRL: 32, START_PC: 5, PINS_INIT: 8, PINDIRS_INIT: 8}

    def value(sm, offset):
        return (0x1357_9BDF * (sm + 1) + offset) & 0xFFFF_FFFF

    for sm in range(4):
        for offset in widths:
            await host.write(regs(sm) + offset, value(sm, offset))
    for sm in range(4):
        for offset, width in widths.items():
            want = value(sm, offset) & ((1 << width) - 1)
            got = await host.read(regs(sm) + offset)
            assert got == want, f"SM{sm} offset {offset:#x}: {got:#x}, wanted {want:#x}"
    for sm in (2, 3):  # plain SMs have no helper registers
        for offset in (HELPERCTRL, CRC_WIDTH, CRC_POLY):
            await host.write(regs(sm) + offset, 0xFFFF_FFFF)
            assert await host.read(regs(sm) + offset) == 0


@cocotb.test()
async def test_irq_rel_wraps_modulo_4(dut):
    """RP2040 3.4.7: the SM number is added to the two low bits of the index; bit 2 is kept."""
    host = await start(dut)
    cases = {2: (3, 1), 3: (1, 0)}  # sm: (index, flag it sets)
    for sm, (index, _) in cases.items():
        await load(host, [irq_set_rel(index), 1], only(sm))
    await host.write(ADDR_CTRL, 0b1100)
    await ClockCycles(dut.clk, 20)
    assert await host.read(ADDR_IRQ) == (1 << 1) | (1 << 0)
    await host.write(ADDR_CTRL, 0)
    await host.write(ADDR_IRQ, 0xFF)
    await load(host, [irq_set_rel(6), 1], only(3))  # 6 + 3: low bits wrap to 1, bit 2 stays
    await host.write(ADDR_CTRL, 0b1000)
    await ClockCycles(dut.clk, 20)
    assert await host.read(ADDR_IRQ) == 1 << 5


@cocotb.test()
async def test_highest_numbered_sm_wins_a_shared_pin(dut):
    host = await start(dut)
    for sm in range(4):
        await load(host, [set_pindirs(1), set_pins(sm & 1), 2], only(sm))  # odd SMs drive 1
    for mask in (0b0001, 0b0011, 0b0101, 0b0110, 0b1001, 0b1100, 0b0111, 0b1111, 0b1110):
        await host.write(ADDR_CTRL, 0)
        await host.write(ADDR_CTRL, mask)
        await ClockCycles(dut.clk, 10)
        await FallingEdge(dut.clk)
        winner = mask.bit_length() - 1
        assert dut.uio_oe.value.to_unsigned() & 1, f"CTRL = {mask:#06b}: pin 0 not driven"
        assert dut.uio_out.value.to_unsigned() & 1 == winner & 1, f"CTRL = {mask:#06b}: SM{winner} lost"
