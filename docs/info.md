<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This chip runs communication protocols as small programs rather than fixed logic. It has four programmable state machines based on the RP2040's PIO, each with TX and RX FIFOs (4 words for SM0 and SM1, 2 for SM2 and SM3) and a clock divider. SM0 and SM1 each have a 32-word instruction memory; SM2 and SM3 share one, as all four do on the RP2040.

State machines 0 and 1 also have protocol helpers, which a program reaches through virtual pins 8 to 13. They include a bit stuffer and unstuffer, an NRZI encoder and decoder, a differential line driver and receiver with end-of-packet handling, and a CRC engine of configurable width. With these, a program can run USB-style links that would be too fast or too long for 32 instructions.

A single-ended mode adapts the same helpers to CAN and adds what a CAN node must do within a bit time: detect an idle bus, stop sending when it loses arbitration, and acknowledge good frames. The sample point within a bit is adjustable. With SM0 sending and SM1 receiving, the chip acts as a CAN 2.0 node. For testing, stuffing can be switched off mid-frame to send stuffing errors or CAN error flags on purpose.

A host microcontroller controls the chip over SPI (mode 0, MSB first). It loads programs, writes configuration, starts the state machines and exchanges data through the FIFOs.

Programs have been tested in simulation, not yet on silicon, for:

- UART transmit and receive
- SPI
- I2C (open-drain)
- JTAG
- SWD host
- PS/2 host
- a USB low-speed host that enumerates a device
- a CAN 2.0 node at up to 1 Mbit/s, with standard and extended frames

Each state machine has a register block: SM0 at `0x30`, SM1 at `0x40`, SM2 at `0x50`, SM3 at `0x60`. The table lists SM0 and SM1; SM2 and SM3 use the same offsets.

Write frames are `[1 aaaaaaa][32 data bits]`. Read frames are `[0 aaaaaaa][8 dummy bits][32 data bits]`. Keeping CS_n low continues a burst to the same address.

| Address | Register | Access | Purpose |
| --- | --- | --- | --- |
| `0x00-0x1F` | `INSTR` | W | Instruction memory: instruction `[15:0]`, targets `[19:16]`, one bit per state machine (bit 16 = SM0; bits 18 and 19 both pick the SM2/SM3 shared memory); 0 writes all of them |
| `0x20` | `CTRL` | R/W | Bit N: SM N enable |
| `0x21` | `FSTAT` | R | FIFO flags, one bit per state machine: TX empty `[27:24]`, TX full `[19:16]`, RX empty `[11:8]`, RX full `[3:0]` |
| `0x22` | `IRQ` | R/W | The 8 PIO IRQ flags; writing 1s clears them |
| `0x23` | `OE_INVERT` | R/W | Per-pin output-enable inversion, for open-drain buses |
| `0x24` | `FDEBUG` | R/W | Sticky FIFO errors, write 1 to clear: TX stall `[27:24]`, TX overflow `[19:16]`, RX underflow `[11:8]`, RX stall or dropped push `[3:0]` |
| `0x25` | `TRIGGER` | R/W | Mask of IRQ flags that drive the trigger output `uo_out[0]` |
| `0x26` | `TIME` | R/W | Free-running clock counter, shared by every state machine (`in` source `100`); a write zeroes it |
| `0x27` | `LINK` | R/W | FIFO links, for forwarding without the MCU: `[0]` SM1's RX FIFO feeds SM2's TX FIFO, `[1]` SM3's RX FIFO feeds SM0's |
| `0x30` / `0x40` | `TXF` | W | Push a word to the TX FIFO |
| `0x31` / `0x41` | `RXF` | R | Read and pop a word from the RX FIFO |
| `0x32` / `0x42` | `CLKDIV` | W | RP2040 layout; integer part only |
| `0x33` / `0x43` | `EXECCTRL` | W | RP2040 layout |
| `0x34` / `0x44` | `SHIFTCTRL` | W | RP2040 layout |
| `0x35` / `0x45` | `PINCTRL` | W | RP2040 layout |
| `0x36` / `0x46` | `START_PC` | W | Program start address |
| `0x37` / `0x47` | `RANDSEED` | R/W | Seed and state of this state machine's random generator (xorshift32, `in` source `101`). A write of 0 sets a fixed non-zero seed |
| `0x38` / `0x48` | `PINS_INIT` | W | Pin levels while the state machine is disabled |
| `0x39` / `0x49` | `PINDIRS_INIT` | W | Pin directions while the state machine is disabled |
| `0x3A` / `0x4A` | `INSTR` | W | Execute this instruction now (state machine enabled) |
| `0x3B` / `0x4B` (SM0, SM1 only) | `HELPERCTRL` | W | Helpers: enable `[0]`, NRZI `[1]`, low speed `[2]`, stuff count `[5:3]`, stuff both levels `[6]`, single-ended (CAN) `[7]`, D+ or CAN TX pin `[10:8]`, CAN ACK `[11]`, sample point in 1/16ths of a bit `[15:12]` (0 = middle), clocks per bit `[31:16]` |
| `0x3C` / `0x4C` (SM0, SM1 only) | `CRC_WIDTH` | W | CRC width in bits |
| `0x3D` / `0x4D` (SM0, SM1 only) | `CRC_POLY` | W | CRC polynomial |

## How to test

Connect the host's SPI pins, then:

1. Write the assembled program to `INSTR`. With bits `[19:16]` at 0, it goes to every state machine.
2. Write the configuration registers while the state machine is disabled.
3. Set its enable bit in `CTRL`.
4. Use `FSTAT`, `TXF` and `RXF` to exchange data.

PIO pin N is `uio[N]`, so a program can use any of the 8 bidirectional pins. For example, with the UART programs, a byte pushed to `SM0_TXF` comes out of the TX pin. A frame received on the RX pin arrives in `SM1_RXF`, with the byte in bits `[31:24]`.

To run the simulation tests, run `make -B` in the `test` directory. The programs are in `programs/*.pio`.

## External hardware

A host microcontroller with SPI on `ui[7:5]` (SCK, CS_n, MOSI) and `uo[7]` (MISO). The device under test connects to the `uio` pins. For USB host use, the host side needs 15 kΩ pull-downs on D+ and D− (USB 2.0 7.1.5.1); a low-speed device provides its own pull-up on D−. CAN needs an external transceiver: its TXD connects to the TX pin and its RXD to the next pin up.
