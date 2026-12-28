# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

An RP2040-PIO-style programmable protocol emulator ASIC for the Jane Street competition, built on the Tiny Tapeout IHP CMOS5L Verilog template. The chip must be reprogrammable after fabrication. Programs exist and are tested in simulation for UART, SPI, I2C, JTAG, SWD, PS/2, a USB low-speed host (enumeration included) and a CAN 2.0 node (send, arbitrate, receive, ACK). Submission deadline: 2027-01-18. Verification methodology is judged.

Work happens on `sa-dev-branch`; `cmos5l` is the CMOS5L integration branch. Don't merge into `main`, because its workflow files conflict.

## Commands

Tests run from `test/` with the repo's venv on `PATH`:

```sh
python3 -m venv .venv && source .venv/bin/activate && pip install -r test/requirements.txt   # first time
cd test
PYTHONPATH= make -B                                  # assemble programs, run all cocotb tests
PYTHONPATH= COCOTB_TEST_FILTER=test_read_burst make -B  # run matching tests (regex on the test name)
make hex                                             # only assemble programs into build/uart.hex
gtkwave tb.fst tb.gtkw                               # view waveforms after a run
make -B GATES=yes                                    # gate-level; needs PDK_ROOT and test/gate_level_netlist.v
```

- `PYTHONPATH=` clears a ROS path on the main dev machine that otherwise injects a pytest plugin and prints a misleading traceback.
- `COCOTB_TEST_FILTER` passes through a shell, so parentheses and pipes in the regex break the command. It searches the whole name, module included (`test_spi.test_...`).
- The full suite (261 tests in 21 modules, listed in `COCOTB_TEST_MODULES`) takes 10 to 20 minutes. To run one module, pass it as a make argument (`make -B COCOTB_TEST_MODULES=test_can`), because an environment variable doesn't override the Makefile. `test_usb_host.test_attach_and_bus_reset` simulates a real 10 ms reset and is the slowest test.
- `python3 scripts/check_tests_catch_bugs.py` (venv active, from anywhere) adds known bugs to temporary copies of the repo and reports any the tests miss. Add a bug to its list when adding a feature. An entry can carry a fifth field, its own `COCOTB_TEST_FILTER`, so that it only runs the tests that should catch it. A full run takes about an hour. Don't edit `src/` while it runs, because it copies the repo when each bug starts.
- `test/test_bit_stuffing.py` with `tb_bit_stuffing.v` and `Makefile.helpers` is a separate unit bench for the stuffer, unstuffer and bit counter: `PYTHONPATH= make -B -f Makefile.helpers`.
- Failing tests made local `make` runs exit non-zero, but the template's CI comment says not to rely on that, so CI also runs `grep failure results.xml`. Read the `TESTS=` summary.

Lint and strict compile, from the repo root:

```sh
verilator --lint-only -Wall -DSIM --top-module tt_um_shadz2911_pio src/*.v
iverilog -g2005 -Wall -DSIM -o /dev/null src/*.v
```

cocotb compiles with `-g2012`, so a passing test does not prove the RTL is Verilog-2005; use the `iverilog -g2005` line for that. Also lint without `-DSIM`, because the Tiny Tapeout flow does. `DECLFILENAME` on `project.v` is expected.

GDS hardening runs in the `gds` GitHub Action (`TinyTapeout/tt-gds-action@ttihp27a`, the release the competition requires) on push.

## RTL rules

- Verilog-2005 with `` `default_nettype none ``. Declare signals before use.
- One clock domain: `clk` only, with synchronous active-low `rst_n`. No derived or gated clocks; slow timing comes from the `clk_div` enable pulse.
- Pass every external input through `sync2` before logic reads it.
- FIFO pushes and pops and memory writes are one-cycle strobes.
- New source files must be added to `source_files` in `info.yaml` by hand. The Makefile picks up `src/*.v` automatically, despite the older comment in `info.yaml`.

## Architecture

`src/project.v` (`tt_um_shadz2911_pio`) is structural only: it has Tiny Tapeout's fixed port list and wires the blocks together. It contains:

- four `pio_sm` instances. SM0 and SM1 each have a `helper_chain` inside; SM2 and SM3 are built with `HAS_HELPERS = 0`, so they have no helpers and no `HELPERCTRL`/CRC registers
- one TX and one RX `fifo` per SM: 4 words deep for SM0 and SM1, 2 for SM2 and SM3 (area; `level` is then 2 bits and zero-extended into `pio_sm`)
- `fifo_link`, between the host and the FIFOs (see `LINK`)
- three 32-word `instr_mem`s: one each for SM0 and SM1, and one that SM2 and SM3 share through two read ports (the RP2040 shares one between all four). Sharing saved ~4k GE and 512 flops after GDS runs timed out in routing. SM2's and SM3's programs must fit in 32 words together; the tests put SM3's at 16 (`test_four_sms.load_for`)
- the shared `irq_flags`
- `pin_mux`
- the host interface (`host_spi` + `host_regs`)

Pins:

- Host SPI: `ui_in[7:5]` = SCK, CS_n, MOSI; `uo_out[7]` = MISO. `uo_out[0]` is the trigger (see `TRIGGER`). The rest of `uo_out` is 0.
- PIO pin N is `uio[N]`, for N = 0 to 7. All of `uio_in` goes through one `sync2`.
- Outputs: `pin_mux` combines all four SMs' pins, and the highest-numbered SM wins where several drive a pin (a CAN node relies on this for its ACK, so keep SM2 and SM3 off the CAN TX pin). `uio_oe` is the combined pindirs XOR `OE_INVERT`.
- With `OE_INVERT` set, pindir 1 releases the pin and pindir 0 pulls it low, which is how I2C runs open-drain.

### Program flow across files

`programs/*.pio` → `scripts/assemble.py` → `test/build/uart.hex`. The tests read that file and load it over SPI. It also reaches `instr_mem.INIT_FILE` through `tb.PROGRAM_HEX` for the `$readmemh` preload, which exists only under `SIM`, so a test can pass on the preload alone unless it overwrites the memory first.

The assembler packs programs back to back and relocates JMP targets, because JMP addresses are absolute. It prints each program's `START_PC`, wrap points and `SIDESET_COUNT`. The tests hardcode the matching config words (`UART_TX_*`, `UART_RX_*`), so changing the program order in `test/Makefile` means updating them too.

Only UART uses that hex image. The other tests assemble their own program and load it over SPI:

- `test/pio_source.py` `load("x.pio")` assembles every `.program` in a file with `adafruit_pioasm` and returns words, wrap points and labels. `relocate(words, offset)` moves a program to another address. JTAG, SWD, PS/2, CAN and the USB host use the loader.
- `test_i2c.py` has its own copy of that loop.
- `test_spi.py`, `test_usb.py` and `test_helpers.py` still use hand-written hex words.

`adafruit_pioasm` 1.3.8 has no `.word` directive, so use `irq N`, not `irq set N`. It doesn't know this chip's `crc` MOV operand either. `pio_source.py` assembles that operand as `x` or `null`, then patches the field.

### Host interface

The MCU controls everything over SPI mode 0, MSB first. `src/host_regs.v` is the source of truth for the register map.

- **Layers:** `host_spi` handles the frame and raises `req` with `wr`, `addr` and `data`. `host_regs` turns those into one-cycle strobes and held registers. `rdata` is combinational and follows `addr`.
- **Frames:** a write is `[1 aaaaaaa][32 data bits]`; a read is `[0 aaaaaaa][8 dummy bits][32 data bits on MISO]`. Holding CS_n low continues as a burst to the same address, and CS_n going high discards a partial frame.
- **Reads:** `req` means "the word has been sent", so it only triggers the pop on `RXF`. It fires on the last data bit, and `miso_shift` reloads one cycle later for a burst. Popping any earlier makes a single read lose the next word.
- **Registers:**
  - `INSTR` `0x00-0x1F`: data bits `[19:16]` pick the memories, one bit per SM (bit 16 = SM0); bits 18 and 19 both pick the shared SM2/SM3 memory; 0 writes all of them
  - `CTRL` `0x20`: per-SM enable, bits `[3:0]`
  - `FSTAT` `0x21`
  - `IRQ` `0x22`: read the 8 flags; writing 1s clears them
  - `OE_INVERT` `0x23`: per-pin output-enable inversion for open-drain buses
  - `FDEBUG` `0x24`: the RP2040 layout (3.7), sticky, write 1 to clear: TXSTALL `[27:24]`, TXOVER `[19:16]`, RXUNDER `[11:8]`, RXSTALL `[3:0]`. A non-blocking PUSH that drops data sets RXSTALL
  - `TRIGGER` `0x25`: a mask of IRQ flags; `uo_out[0]` is high while any masked flag is set, one clock after it
  - `TIME` `0x26`: the shared timestamp. It counts every `clk` (not `clkdiv` ticks) and a write zeroes it. Programs read it with `in` source `100`, which is reserved on the RP2040
  - `LINK` `0x27`: two fixed pairs, so a man in the middle can forward both ways. `[0]`: SM1's RX FIFO feeds SM2's TX FIFO; `[1]`: SM3's RX FIFO feeds SM0's. (The GDS run with any-to-any links and broadcast stalled in detailed routing with 154k violations; links were the main new cross-chip wiring, so they were cut down to these two buses.) A word moves when the source isn't empty and the destination has room. One word per clock, safe to change while running. While linked, host writes to that TX FIFO are dropped and set TXOVER, and host reads of that RX FIFO return 0, don't pop, and set RXUNDER
- **Per-SM block** at `0x30` / `0x40` / `0x50` / `0x60`, by offset. Only `RXF` and `RANDSEED` can be read; the config registers are write-only and read as 0, because their read mux was about 4% of the chip (Yosys, 2026-12-25):
  - `0` `TXF`, `1` `RXF`
  - `2` `CLKDIV`, `3` `EXECCTRL`, `4` `SHIFTCTRL`, `5` `PINCTRL`
  - `6` `START_PC`, `7` `RANDSEED`: this SM's xorshift32 state. Programs read it with `in` source `101` (reserved on the RP2040), which takes the low n bits and steps it once; a stalled IN doesn't step it. A write sets it, and 0 becomes `0x2545F491 ^ SM number`, the reset value. A read returns the value the next IN gets
  - `8` `PINS_INIT`, `9` `PINDIRS_INIT`
  - `A` `INSTR` (a forced instruction; it runs only while the SM is enabled)
  - `B` `HELPERCTRL`, `C` `CRC_WIDTH`, `D` `CRC_POLY` (SM0 and SM1 only)
- `0x70`-`0x7F` are free.
- **FSTAT bits**, the RP2040 layout (SM0 is the lowest bit of each field): RX full `[3:0]`, RX empty `[11:8]`, TX full `[19:16]`, TX empty `[27:24]`.
- **Startup:** SMs reset disabled. A disabled SM holds `pc` at `start_pc` and its pins at `PINS_INIT`, which resets to all high so UART lines idle correctly. Write config only while disabled.
- **What survives a disable:** x, y, OSR and ISR are kept, and `pc` goes back to `start_pc`.
- **SCK limits in simulation:** writes work at `clk/4`, but burst reads need `clk/6` or slower. That's with ideal pins and SCK lined up with `clk`; plan on `clk/8` for silicon.

### `pio_sm.v`

The header comment states the execution rule. An instruction is issued on a `clkdiv_tick` with `delay_cnt == 0`.

- **Stalls:** a stalled instruction changes nothing and starts no delay. Each `stall` term must be qualified by its own opcode, because bits `[7:5]` mean different things per instruction.
- **Side-set exception:** side-set applies on every issue, even when stalled. It comes after the `if (!stall)` block because the last non-blocking write wins, and side-set must beat OUT and SET on a shared pin.
- **Combinational vs clocked:** decisions needed in the same cycle (`jmp_taken`, `next_pc`, `stall`, `tx_pop`, `rx_push`) are combinational. State changes are in the clocked block, inside `if (!stall)`.
- **Runtime config:** `clkdiv`, `execctrl`, `shiftctrl` and `pinctrl` use the RP2040 `SMx_*` bit layout and are sliced into named wires at the top of the module. They are runtime signals, so don't use them as widths, part-select bounds or `generate` conditions. Pin writes use a window per instruction type (SET, OUT/MOV, side-set): a data vector and a mask, each shifted up by the base pin once, then a per-pin loop that checks one mask bit (so a side-set still overrides only its own pins). Avoid per-pin `integer` arithmetic: it synthesizes to 32-bit adders and wide muxes.
- **One shifter:** IN and OUT share a 64-bit right shifter (`sh`); left shifts are bit reverses of right shifts. The comment above it lists what each of the four cases feeds in and takes out.
- **Encodings that are easy to miss:** a threshold or OUT/IN bit count of 0 means 32. Shifting 32 bits by 32 gives 0, so `n = 32` needs special-casing. Only 8 real pins exist. Pins 8 to 13 are the helper pins when `HELPERCTRL[0]` is set, and pin indexes above that read as 0.
- **Autopull:** the refill happens only when an OUT runs (`ap_needed`), not in the background as on the RP2040. `tx_pop` must include `!stall`: without it, an OUT that stalls on a stuffed bit and needs a new word loses that word.
- **MOV:** a MOV to OSR or ISR resets that register's shift count. MOV STATUS uses `EXECCTRL[4:0]`.
- **Not implemented:** OUT to ISR (a `TODO`) and OUT to PC, the fractional clock divider, and FIFO join.

### Protocol helpers (`helper_chain.v`)

Each SM has a chain of fixed hardware for USB and CAN lines, which a PIO program can't do quickly enough on its own:

- **Send:** bit stuffer → NRZI encoder → line driver.
- **Receive:** line receiver → NRZI decoder → bit unstuffer → a one-bit mailbox.
- **CRC:** a `crc_engine` taps received bits while listening, and sent data bits otherwise.
- **CAN only:** `bit_monitor` (arbitration and bit errors) and `ack_driver`. See the CAN section.

The program reaches the helpers through virtual pins 8 to 13:

| Pin | Write | Read |
| --- | --- | --- |
| 8 | send a bit | the received bit |
| 9 | 1 = send EOP (CAN: end of frame) | bit ready, or EOP |
| 10 | CRC enable | EOP seen (use it as the JMP pin); CAN: bus idle |
| 11 | listen | packet in progress |
| 12 | 1 = stuffing off: no stuffed bits, and the run count starts again on each bit. Sends stuffing errors and CAN error flags on purpose. A write applies to a bit sent by the same instruction; it clears when the SM is disabled | stuffing error |
| 13 | — | CAN: a sent bit didn't match the bus |

The CRC is a MOV operand that uses reserved codes: `mov crc, <src>` is destination `011`, and `mov <dst>, crc` is source `100`. An IN that covers pin 8 consumes the mailbox bit.

`HELPERCTRL` fields:

| Bits | Meaning |
| --- | --- |
| `[0]` | enable |
| `[1]` | NRZI |
| `[2]` | low speed |
| `[5:3]` | stuff count (0 = off) |
| `[6]` | stuff on both levels |
| `[7]` | single-ended mode (CAN): TX = D+ pin, RX = the next pin |
| `[10:8]` | D+ pin (D− is the next pin) |
| `[11]` | CAN: ACK good frames |
| `[15:12]` | sample point in 1/16ths of a bit (0 = the middle) |
| `[31:16]` | clocks per bit, which must match the program's bit time |

`CRC_WIDTH` and `CRC_POLY` set the CRC.

Rules that were bugs once (each has a planted-bug check):

- A write to pin 8, or a write of 1 to pin 9, stalls while a stuffed bit is on the line. A stuffed bit that is still pending goes out before an EOP (USB 2.0 8.3.5).
- The decoder and unstuffer reset after every EOP and whenever listen is off. Otherwise a packet the SM cut off leaves a stale NRZI level behind.
- Writing EOP while idle sends a bare EOP: the low-speed keep-alive (USB 2.0 11.8.4.1).
- While the line driver is active it owns D+ and D−, and overrides the SM's own pin writes.

### USB low-speed host (`programs/usb_host.pio`, `test/test_usb_host.py`)

SM0 sends and SM1 receives. The images were made for one shared 32-word memory, so the MCU reloads one for each kind of transaction. With a memory per SM that may no longer be necessary, but the programs and test haven't been changed:

- IN: `usb_token` + `usb_in_receive`, 28 words
- SETUP/OUT: `usb_out_send` + `usb_out_receive`, 30 words
- bus reset: `usb_bus_reset`

Hand-off between the two SMs uses IRQ 0 (SM0 → SM1, "listen now") and IRQ 2 (done, read by the MCU).

Techniques worth knowing before changing these programs:

- **CRC16 append:** `mov x, ~crc; mov osr, ::x; out null, 16`, then `out pins, 1` until `!osre`.
- **IN receive loop:** it counts bits in x, which wraps past 0 after the first 16. `in x, 32` pushes the inverted count, and the MCU undoes the inversion.
- **Time-out recovery:** the MCU forces instructions, then a JMP to the exported `listen` label. A forced instruction only runs while the SM is enabled.

`UsbDevice` in the test is a device model with its own bit clock. It checks gaps and time-outs against USB 2.0 chapter 7, and the test runs a full enumeration against it (GET_DESCRIPTOR, SET_ADDRESS, SET_CONFIGURATION).

`test_usb.py` is the older single-IN-transaction demo. It uses hand hex, and its ACK-gap measurement reads one bit short.

### CAN 2.0 (`programs/can.pio`)

The spec is Bosch CAN 2.0, Part B. `can_rx` (32 words) and `can_tx` (20 words) make a full node: `can_tx` on SM0 and `can_rx` on SM1, each in its own memory. The header comments in `can.pio` define the FIFO formats and pin setup. Give SM1 `PINDIRS_INIT` 0, because it wins over SM0 on the shared TX pin and should only drive it to ACK.

`HELPERCTRL[7]` turns on single-ended mode. Use it with stuff count 5 on both levels, no NRZI, `CRC_WIDTH` 15 and `CRC_POLY` 0x4599. In this mode:

- **Bus idle** (pin 10) goes high after 9 recessive bits, because the earliest start of frame comes after 10 (3.2.5). `can_tx` waits 2 more bits, or joins in as soon as another node starts.
- **Resync** uses recessive → dominant edges only (section 10).
- **Bit monitor:** it compares each sent bit with RX, late in the bit because RX lags TX. After a mismatch the line stays recessive until the next frame starts. The program runs on to the end, which also empties the frame out of the FIFO.
- **End of frame** is one recessive bit (the CRC delimiter), with no SE0.
- **ACK:** the program marks the end of a frame by turning listen off during the last CRC bit. If the CRC is 0, there was no stuffing error and the other SM isn't sending, `ack_driver` drives the ACK slot. A stuffed bit after the CRC moves the slot one bit later.
- **Sample point:** `helper_chain` turns `HELPERCTRL[15:12]` into clocks for the receiver, the bit monitor and the ACK timer. At 0 the bit monitor compares at 5/8 of the bit, not the middle.

Not supported as such: error or overload frames, though a program can send an error flag with stuffing off (pin 12); error counters, and resync while sending (so arbitration needs a crystal-accurate clock). The MCU should check the CRC of every received frame itself, because the words of a cut-off frame can run into the next one's.

Tests, on a wired-AND bus model:

- `test_can.py`: receiving
- `test_can_send.py`: sending and arbitration
- `test_can_node.py`: ACKs, and a full node

### SWD (`programs/swd.pio`, `test/test_swd.py`) and PS/2 (`programs/ps2.pio`, `test/test_ps2.py`)

Both are plain PIO programs without the helpers, 13 and 25 words. In SWD the MCU runs the protocol and the PIO moves the bits, so parity and ACK handling are in the MCU. PS/2 is a host: it receives device frames and sends commands, open-drain through `OE_INVERT`, and the MCU checks parity.

### JTAG (`programs/jtag.pio`, `test/test_jtag.py`)

Two instructions: OUT (TDI, TMS) with TCK low for 3 cycles, then IN TDO with TCK high for 2 cycles. TCK runs at clk/5 when CLKDIV is 1.

The low time can't be shorter, because TDO changes on the TCK fall and needs 2 cycles through `sync2` before IN can sample it. For the same reason, the SPI program reads MISO one bit late at CLKDIV 1, and its tests run at CLKDIV 4.

### FIFO naming

`smN_tx_*` is system → SM and `smN_rx_*` is SM → system. With right-shift and autopush at 8, a received byte sits in bits `[31:24]` of the FIFO word.

## Known gaps before submission

- Timing fails in the slow corner: the GDS run of 2026-12-17 (20 ns clock) missed by 9.26 ns, on paths from the instruction memory read through decode and execute. The plan is to register that read once the features are done.
- That run used 39.8% of 6x4 tiles. A later run with CAN and two memories used 33% of 8x4. The four-SM design hasn't been hardened yet.
- Gate-level simulation hasn't been done. Yosys isn't installed; ask before installing it.
- `check_tests_catch_bugs.py` has no planted bugs for JTAG, SWD or PS/2, and two entries no longer match the code ("WAIT polarity flipped" and "helpers: stuffed bit lasts one clock").
- The SPI CLKDIV 1 latency caveat (see JTAG above) isn't written up in `docs/`.

## Reference

The RP2040 datasheet, chapter 3, is the behavioural spec for the PIO. The USB 2.0 specification is the spec for the USB helpers and the host program: chapter 7 covers timing and reset, chapter 8 covers packets, CRC and stuffing, and 11.8.4.1 covers keep-alive. Cite section numbers in comments. IEEE 1149.1 is the spec for the JTAG TAP model, ARM IHI 0031 (ADIv5) for SWD, and Bosch CAN 2.0 Part B for CAN.

`docs/*.md` holds short per-instruction notes. `docs/USB_work.md` covers the helper design, and `docs/info.md` is the Tiny Tapeout datasheet source.
