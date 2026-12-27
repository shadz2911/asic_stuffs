# SPDX-License-Identifier: Apache-2.0
"""Four state machines: SM2 and SM3 next to SM0 and SM1.

Covers what changed when the chip went from two SMs to four: the memory select
in INSTR data bits [19:16] and the memory SM2 and SM3 share, the 4-bit CTRL,
the RP2040 FSTAT layout, the SM2/SM3 register blocks at 0x50 and 0x60, IRQ
relative numbering modulo 4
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


SM3_BASE = 16  # SM2 and SM3 share one memory, so SM3's programs go in its top half


async def load_for(host, sm, words):
    """Loads one SM's program (all JMPs, if any, target its own words).

    SM3's goes at SM3_BASE with its JMP targets moved up (they are absolute) and
    START_PC set there, so it doesn't overwrite SM2's. Load while disabled.
    """
    if sm == 3:
        moved = [word + SM3_BASE if word >> 13 == 0 else word for word in words]  # opcode 000 = JMP
        await load(host, moved, only(3), SM3_BASE)
        await host.write(regs(3) + START_PC, SM3_BASE)
    else:
        await load(host, words, only(sm))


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
async def test_each_sm_runs_its_own_program(dut):
    host = await start(dut)
    for sm in range(4):
        await load_for(host, sm, push_once(4 + sm))
    assert await run_once(dut, host) == [4, 5, 6, 7]


@cocotb.test()
async def test_memory_select_with_several_bits_and_with_none(dut):
    host = await start(dut)
    for sm in range(4):
        await load_for(host, sm, push_once(4 + sm))
    await load(host, [set_x(9)], only(0) | only(1))
    assert await run_once(dut, host) == [9, 9, 6, 7]
    await load(host, [set_x(10)], only(3))  # the shared memory: SM2's word 0
    assert await run_once(dut, host) == [9, 9, 10, 7]
    await load(host, [set_x(11)], only(1) | only(2), SM3_BASE)  # SM1's word is past its program
    assert await run_once(dut, host) == [9, 9, 10, 11]
    await load(host, [set_x(12)])  # no select bits: every memory
    assert await run_once(dut, host) == [12, 12, 12, 11]
    await load(host, [set_x(13)], base=SM3_BASE)
    assert await run_once(dut, host) == [12, 12, 12, 13]


@cocotb.test()
async def test_sm2_and_sm3_can_run_the_same_words(dut):
    """Both read ports can fetch the same address, as on the RP2040."""
    host = await start(dut)
    await load(host, push_once(8), only(2))
    await host.write(regs(3) + START_PC, 0)
    assert (await run_once(dut, host))[2:] == [8, 8]  # SM0/SM1 run whatever the SIM preload left


@cocotb.test()
async def test_ctrl_enables_each_sm_on_its_own(dut):
    host = await start(dut)
    for sm in range(4):
        await load_for(host, sm, push_once(4 + sm))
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
        await load_for(host, sm, push_forever(sm))
    await host.write(ADDR_CTRL, 1 << 2)
    await ClockCycles(dut.clk, 50)
    for _ in range(2):
        await host.write(regs(3) + TXF, 0x1234)  # SM3 is disabled, so nothing pulls; 2 deep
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


IN_TIME = 0x4080  # in time, 32 (IN source 100)
AUTOPUSH = 1 << 16  # SHIFTCTRL, push threshold 0 = 32


@cocotb.test()
async def test_each_sm_decodes_its_own_config_registers(dut):
    """Config registers are write-only, so each is checked by what it does.

    SM s starts at its own START_PC (s + 1, plus SM3_BASE for SM3) and wraps there
    (EXECCTRL), where it autopushes the timestamp (SHIFTCTRL) once every s + 2
    clocks (CLKDIV). Every word before START_PC jumps to itself, so starting at the
    program's first word would push nothing.
    While disabled, pins 2s and 2s + 1 show its PINS_INIT and PINDIRS_INIT.
    """
    host = await start(dut)
    for sm in range(4):
        await load_for(host, sm, list(range(sm + 1)) + [IN_TIME])
        pc = (SM3_BASE if sm == 3 else 0) + sm + 1
        await host.write(regs(sm) + START_PC, pc)
        await host.write(regs(sm) + EXECCTRL, (pc << 12) | (pc << 7))
        await host.write(regs(sm) + SHIFTCTRL, AUTOPUSH)
        await host.write(regs(sm) + CLKDIV, (sm + 2) << 16)
        await host.write(regs(sm) + PINDIRS_INIT, 0b11 << (2 * sm))
        await host.write(regs(sm) + PINS_INIT, 0b01 << (2 * sm))
    await ClockCycles(dut.clk, 3)
    assert dut.uio_oe.value.to_unsigned() == 0xFF
    assert dut.uio_out.value.to_unsigned() == 0b0101_0101
    for sm in range(4):
        for offset in (CLKDIV, EXECCTRL, SHIFTCTRL, PINCTRL, START_PC, PINS_INIT, PINDIRS_INIT,
                       HELPERCTRL, CRC_WIDTH, CRC_POLY):
            assert await host.read(regs(sm) + offset) == 0, f"SM{sm} offset {offset:#x} should read 0"
    await host.write(ADDR_CTRL, ALL)
    await ClockCycles(dut.clk, 40)
    for sm in range(4):
        first = await host.read(regs(sm) + RXF)
        second = await host.read(regs(sm) + RXF)
        assert second - first == sm + 2, f"SM{sm}: timestamps {first}, {second}"


@cocotb.test()
async def test_irq_rel_wraps_modulo_4(dut):
    """RP2040 3.4.7: the SM number is added to the two low bits of the index; bit 2 is kept."""
    host = await start(dut)
    cases = {2: (3, 1), 3: (1, 0)}  # sm: (index, flag it sets)
    for sm, (index, _) in cases.items():
        await load_for(host, sm, [irq_set_rel(index), 1])
    await host.write(ADDR_CTRL, 0b1100)
    await ClockCycles(dut.clk, 20)
    assert await host.read(ADDR_IRQ) == (1 << 1) | (1 << 0)
    await host.write(ADDR_CTRL, 0)
    await host.write(ADDR_IRQ, 0xFF)
    await load_for(host, 3, [irq_set_rel(6), 1])  # 6 + 3: low bits wrap to 1, bit 2 stays
    await host.write(ADDR_CTRL, 0b1000)
    await ClockCycles(dut.clk, 20)
    assert await host.read(ADDR_IRQ) == 1 << 5


@cocotb.test()
async def test_highest_numbered_sm_wins_a_shared_pin(dut):
    host = await start(dut)
    for sm in range(4):
        await load_for(host, sm, [set_pindirs(1), set_pins(sm & 1), 2])  # odd SMs drive 1
    for mask in (0b0001, 0b0011, 0b0101, 0b0110, 0b1001, 0b1100, 0b0111, 0b1111, 0b1110):
        await host.write(ADDR_CTRL, 0)
        await host.write(ADDR_CTRL, mask)
        await ClockCycles(dut.clk, 10)
        await FallingEdge(dut.clk)
        winner = mask.bit_length() - 1
        assert dut.uio_oe.value.to_unsigned() & 1, f"CTRL = {mask:#06b}: pin 0 not driven"
        assert dut.uio_out.value.to_unsigned() & 1 == winner & 1, f"CTRL = {mask:#06b}: SM{winner} lost"
