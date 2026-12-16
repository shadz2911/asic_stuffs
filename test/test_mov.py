# SPDX-License-Identifier: Apache-2.0
"""MOV (datasheet 3.4.8): every source, operation and destination, checked at the pins.

Values are read back by IN-ing a register into the ISR and pushing it to SM0's RX
FIFO, which the MCU reads over SPI. Pin and PC tests watch uio[0].
"""

import random

import cocotb
from cocotb.triggers import ClockCycles

from test_uart_tx import ADDR_CTRL
from test_irq_flags import SM0, SM0_REGS, REG_EXECCTRL, REG_PINCTRL, REG_PINDIRS_INIT, pin, pin_becomes, set_pin, start

ADDR_FSTAT = 0x21
ADDR_TXF = 0x30
ADDR_RXF = 0x31
REG_SHIFTCTRL = 4
FSTAT_SM0_RX_EMPTY = 1 << 8
EXECCTRL_NO_WRAP = 0x0001F000

# MOV destinations and sources (3.4.8.2)
PINS, X, Y, NULL, EXEC, PC, ISR, OSR = 0, 1, 2, 3, 4, 5, 6, 7  # NULL is a source, EXEC/PC destinations
STATUS = 5
NONE, INVERT, REVERSE = 0, 1, 2

PULL = 0x80A0  # pull block
PUSH = 0x8020  # push block
PUSH_IFFULL = 0x8060  # push iffull block


def mov(dest, src, op=NONE):
    return 0xA000 | (dest << 5) | (op << 3) | src


def in_(src, count):
    return 0x4000 | (src << 5) | (count & 31)


def set_(dest, value):
    return 0xE000 | (dest << 5) | value


def jmp(addr, cond=0):
    return (cond << 5) | addr


def emit(src):
    """Two instructions that send a 32-bit register to the RX FIFO."""
    return [in_(src, 32), PUSH]


async def read_rx(host, polls=200):
    for _ in range(polls):
        if not await host.read(ADDR_FSTAT) & FSTAT_SM0_RX_EMPTY:
            return await host.read(ADDR_RXF)
    assert False, "nothing reached the RX FIFO"


async def rx_empty(host):
    return bool(await host.read(ADDR_FSTAT) & FSTAT_SM0_RX_EMPTY)


async def run(dut, program, tx_words=(), **kwargs):
    host = await start(dut, program, **kwargs)
    for word in tx_words:
        await host.write(ADDR_TXF, word)
    return host


def reverse32(value):
    return int(f"{value:032b}"[::-1], 2)


@cocotb.test()
async def test_mov_copies_between_registers(dut):
    value = 0xDEADBEEF
    host = await run(dut, [PULL, mov(X, OSR), mov(Y, X)] + emit(Y) + emit(X), tx_words=[value])
    await host.write(ADDR_CTRL, SM0)
    assert await read_rx(host) == value, "mov y, x"
    assert await read_rx(host) == value, "mov x, osr"


@cocotb.test()
async def test_mov_from_null_clears(dut):
    host = await run(dut, [set_(X, 31), mov(X, NULL)] + emit(X))
    await host.write(ADDR_CTRL, SM0)
    assert await read_rx(host) == 0


@cocotb.test()
async def test_mov_invert(dut):
    value = 0x12345678
    host = await run(dut, [PULL, mov(X, OSR, INVERT)] + emit(X) + [mov(Y, NULL, INVERT)] + emit(Y), tx_words=[value])
    await host.write(ADDR_CTRL, SM0)
    assert await read_rx(host) == value ^ 0xFFFFFFFF
    assert await read_rx(host) == 0xFFFFFFFF, "mov y, ~null"


@cocotb.test()
async def test_mov_bit_reverse(dut):
    values = [0x00000001, 0x80000000, 0x12345678, random.getrandbits(32)]
    program = []
    for _ in values:
        program += [PULL, mov(X, OSR, REVERSE)] + emit(X)
    host = await run(dut, program, tx_words=values)
    await host.write(ADDR_CTRL, SM0)
    for value in values:
        assert await read_rx(host) == reverse32(value), f"reverse of {value:#010x}"


@cocotb.test()
async def test_nop_changes_nothing(dut):
    """nop is mov y, y: Y must keep its value."""
    host = await run(dut, [set_(Y, 21), mov(Y, Y), mov(Y, Y)] + emit(Y))
    await host.write(ADDR_CTRL, SM0)
    assert await read_rx(host) == 21


@cocotb.test()
async def test_mov_to_isr_resets_the_input_count(dut):
    """3.4.8.2: the input shift counter is reset to 0 (empty), so a conditional push doesn't fire."""
    host = await run(
        dut,
        [set_(X, 3), in_(X, 8), mov(ISR, X), PUSH_IFFULL, PUSH],
    )
    await host.write(SM0_REGS + REG_SHIFTCTRL, 8 << 20)  # push threshold 8
    await host.write(ADDR_CTRL, SM0)
    assert await read_rx(host) == 3, "the unconditional PUSH should send the MOVed value"
    await ClockCycles(dut.clk, 50)
    assert await rx_empty(host), "PUSH IFFULL fired: the MOV didn't reset the input count"


@cocotb.test()
async def test_mov_to_osr_resets_the_output_count(dut):
    """3.4.8.2: the output shift counter is reset to 0 (full), so !OSRE is true straight after."""
    # 0: mov osr, ~null  1: jmp !osre 3  2: jmp 2 (pin stays low)  3: set pins 1
    host = await run(dut, [mov(OSR, NULL, INVERT), jmp(3, cond=7), jmp(2), set_pin(1)])
    await host.write(ADDR_CTRL, SM0)
    await pin_becomes(dut, 1)


@cocotb.test()
async def test_mov_osr_then_out(dut):
    host = await run(dut, [set_(X, 27), mov(OSR, X), 0x6040] + emit(Y))  # 0x6040 = out y, 32
    await host.write(ADDR_CTRL, SM0)
    assert await read_rx(host) == 27


@cocotb.test()
async def test_mov_pins_uses_the_out_mapping(dut):
    value = 0x000000A5
    host = await run(dut, [PULL, mov(PINS, OSR)], tx_words=[value])
    await host.write(SM0_REGS + REG_PINCTRL, 8 << 20)  # OUT: 8 pins from pin 0
    await host.write(SM0_REGS + REG_PINDIRS_INIT, 0xFF)
    await host.write(ADDR_CTRL, SM0)
    await ClockCycles(dut.clk, 50)
    assert dut.uio_out.value.to_unsigned() == value


@cocotb.test()
async def test_mov_from_pins_uses_the_in_mapping(dut):
    """IN base 2: bit 0 is pin 2; pins past 7 don't exist and read 0."""
    host = await run(dut, [mov(X, PINS)] + emit(X))
    await host.write(SM0_REGS + REG_PINCTRL, 2 << 15)  # IN base = pin 2
    dut.uio_in.value = 0b1011_0100
    await ClockCycles(dut.clk, 10)
    await host.write(ADDR_CTRL, SM0)
    assert await read_rx(host) == 0b1011_0100 >> 2


@cocotb.test()
async def test_mov_pc_jumps(dut):
    # 0: set x, 4  1: mov pc, x  2: set pins 0 (skipped)  3: jmp 3  4: set pins 1
    host = await run(dut, [set_(X, 4), mov(PC, X), set_pin(0), jmp(3), set_pin(1)])
    await host.write(ADDR_CTRL, SM0)
    await pin_becomes(dut, 1)


@cocotb.test()
async def test_mov_exec_runs_the_register(dut):
    host = await run(dut, [PULL, mov(X, OSR), mov(EXEC, X)], tx_words=[set_pin(1)])
    await host.write(ADDR_CTRL, SM0)
    await pin_becomes(dut, 1)


@cocotb.test()
async def test_mov_exec_then_memory_resumes(dut):
    """The executed instruction doesn't advance pc, so the next memory word still runs."""
    host = await run(dut, [PULL, mov(EXEC, OSR), set_(X, 9)] + emit(X), tx_words=[set_(X, 30)])
    await host.write(ADDR_CTRL, SM0)
    assert await read_rx(host) == 9, "the word after MOV EXEC was skipped or the exec'd SET came last"


@cocotb.test()
async def test_mov_status_tx_level(dut):
    """STATUS_SEL 0: all-ones if TX FIFO level < N (EXECCTRL[3:0])."""
    for run_index, (queued, n, expected) in enumerate([(0, 1, 0xFFFFFFFF), (2, 1, 0), (2, 3, 0xFFFFFFFF), (0, 0, 0)]):
        host = await start(dut, [mov(X, STATUS)] + emit(X), sm0_execctrl=EXECCTRL_NO_WRAP | n, start_clock=run_index == 0)
        for word in range(queued):
            await host.write(ADDR_TXF, word)
        await host.write(ADDR_CTRL, SM0)
        assert await read_rx(host) == expected, f"TX level {queued}, N {n}"


@cocotb.test()
async def test_mov_status_rx_level(dut):
    """STATUS_SEL 1 compares the RX FIFO instead: with 2 words in TX but RX empty, N=1 gives all-ones."""
    host = await start(dut, [mov(X, STATUS)] + emit(X), sm0_execctrl=EXECCTRL_NO_WRAP | (1 << 4) | 1)
    await host.write(ADDR_TXF, 1)
    await host.write(ADDR_TXF, 2)
    await host.write(ADDR_CTRL, SM0)
    assert await read_rx(host) == 0xFFFFFFFF
