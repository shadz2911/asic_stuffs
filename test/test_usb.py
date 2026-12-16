# SPDX-License-Identifier: Apache-2.0
"""The chip as a USB low-speed host, talking to a modelled low-speed device.

The device (LowSpeedDevice) runs on its own clock, 1.5 Mbit/s with an optional
drift, so the chip's clock recovery is tested against a rate it doesn't share.
It decodes the host's token (NRZI, un-stuffing, CRC5 check), replies with DATA
(CRC16) or NAK after a turnaround gap, and times the host's ACK.

On the chip, using the protocol helpers on uio[4] (D+) / uio[5] (D-):
  SM0 sends the IN token, then raises IRQ flag 0.
  SM1 waits for the flag, listens, checks the reply's CRC16 on chip, and if it
  is good sends the ACK itself, a few bit times later.
CRC parameters are CRC-5/USB and CRC-16/USB from the reveng CRC catalogue.
"""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from test_uart_tx import ADDR_CTRL, ADDR_INSTR, reset_chip

HALF_PERIOD = 4
ADDR_FSTAT = 0x21
SM0, SM1 = 0x30, 0x40
EXECCTRL, SHIFTCTRL, PINCTRL, START_PC = 3, 4, 5, 6
HELPERCTRL, CRC_WIDTH, CRC_POLY = 0xB, 0xC, 0xD
TXF, RXF = 0, 1
FSTAT_SM1_RX_EMPTY = 1 << 9

DP, DM = 4, 5
CHIP_BIT_PERIOD = 33          # 50 MHz / 1.5 MHz = 33.3, rounded: 1% off the real rate
REAL_CLOCKS_PER_BIT = 50e6 / 1.5e6

PID_IN, PID_DATA0, PID_DATA1, PID_ACK, PID_NAK = 0x69, 0xC3, 0x4B, 0xD2, 0x5A
SYNC = 0x80                   # 00000001 sent LSB first: KJKJKJKK on the wire

J, K, SE0 = "J", "K", "SE0"
PINS_FOR = {J: (0, 1), K: (1, 0), SE0: (0, 0)}  # low speed: J = D- high


# ---- CRCs (reveng: CRC-5/USB, CRC-16/USB; refin = refout = true) ----

def bits_lsb_first(data):
    return [(byte >> i) & 1 for byte in data for i in range(8)]


def crc_reflected(bits, width, poly, init, xorout):
    reflected_poly = int(f"{poly:0{width}b}"[::-1], 2)
    reg = init
    for bit in bits:
        reg = (reg >> 1) ^ reflected_poly if (reg ^ bit) & 1 else reg >> 1
    return reg ^ xorout


def crc5_usb(bits):
    return crc_reflected(bits, 5, 0x05, 0x1F, 0x1F)


def crc16_usb(data):
    return crc_reflected(bits_lsb_first(data), 16, 0x8005, 0xFFFF, 0xFFFF)


def chip_crc_engine(bits, width=16, poly=0x8005, init=0xFFFF):
    """What crc_engine computes: shift left, no reflection, fed bits in wire order."""
    reg, mask = init, (1 << width) - 1
    for bit in bits:
        feedback = ((reg >> (width - 1)) & 1) ^ bit
        reg = ((reg << 1) ^ (poly if feedback else 0)) & mask
    return reg


def token_bytes(pid, address, endpoint):
    field = [(address >> i) & 1 for i in range(7)] + [(endpoint >> i) & 1 for i in range(4)]
    value = address | (endpoint << 7) | (crc5_usb(field) << 11)  # CRC appended LSB first
    return [SYNC, pid, value & 0xFF, value >> 8]


# ---- Line coding (the device side, in Python) ----

def encode(data):
    """Bytes -> J/K/SE0 symbols: LSB first, stuff a 0 after six 1s, NRZI from J, then EOP."""
    bits, ones = [], 0
    for bit in bits_lsb_first(data):
        bits.append(bit)
        ones = ones + 1 if bit else 0
        if ones == 6:
            bits.append(0)
            ones = 0
    symbols, line = [], J
    for bit in bits:
        if bit == 0:
            line = K if line == J else J
        symbols.append(line)
    return symbols + [SE0, SE0, J]


def decode(symbols):
    """J/K symbols -> (bytes, stuffing error)."""
    bits, previous = [], J
    for symbol in symbols:
        bits.append(1 if symbol == previous else 0)
        previous = symbol
    data_bits, ones, error, skip = [], 0, False, False
    for bit in bits:
        if skip:
            error |= bit != 0
            skip, ones = False, 0
            continue
        data_bits.append(bit)
        ones = ones + 1 if bit else 0
        if ones == 6:
            skip, ones = True, 0
    data = [sum(data_bits[i + j] << j for j in range(8)) for i in range(0, len(data_bits) - 7, 8)]
    return data, error or skip  # six 1s then the EOP: the stuffed 0 is missing (USB 2.0 8.3.5)


class LowSpeedDevice:
    """A low-speed USB device on the bus, with its own bit clock."""

    def __init__(self, address=5, endpoint=1, drift=0.0, corrupt_crc=False):
        self.address = address
        self.endpoint = endpoint
        self.bit = REAL_CLOCKS_PER_BIT * (1 + drift)
        self.corrupt_crc = corrupt_crc
        self.queue = []           # payloads to send on IN
        self.toggle = 0
        self.received = []        # (bytes, stuff error) of each packet heard
        self.acks = []            # gap from our EOP to the ACK's start, in bit times
        self.no_ack = 0
        self.drive = None         # (dp, dm) while transmitting
        self.state = "idle"
        self.cycle = 0
        self.last_jk = J

    def _send(self, data, after):
        self.tx_symbols = encode(data)
        self.after_tx = after
        self.state = "turnaround"

    def _packet_done(self, data, error):
        self.received.append((data, error))
        was_waiting = self.state == "wait_ack"
        self.state = "idle"
        if len(data) < 2 or data[0] != SYNC:
            return
        if was_waiting:
            if data[1] == PID_ACK:
                self.acks.append((self.rx_start - self.tx_end) / self.bit)
                self.toggle ^= 1
                self.queue.pop(0)
            return
        if data[1] == PID_IN and len(data) == 4:
            value = data[2] | (data[3] << 8)
            field = [(value >> i) & 1 for i in range(11)]
            if crc5_usb(field) != value >> 11:
                return  # bad token: a device stays silent
            if (value & 0x7F, (value >> 7) & 0xF) != (self.address, self.endpoint):
                return
            # Reply 3 bit times after the host's EOP ends (we saw SE0 mid-bit: 2.5 bits remain)
            self.reply_at = self.cycle + 2.5 * self.bit + 3 * self.bit
            if self.queue:
                payload = list(self.queue[0])
                crc = crc16_usb(payload)
                if self.corrupt_crc:
                    payload[0] ^= 0x01
                pid = PID_DATA1 if self.toggle else PID_DATA0
                self._send([SYNC, pid] + payload + [crc & 0xFF, crc >> 8], "wait_ack")
            else:
                self._send([SYNC, PID_NAK], "idle")

    def step(self, wire):
        """Called once per clock with the bus state."""
        self.cycle += 1
        c = self.cycle
        if self.state == "turnaround":
            if c >= self.reply_at:
                self.state, self.tx_start = "tx", c
            else:
                return
        if self.state == "tx":
            index = int((c - self.tx_start) / self.bit)
            if index < len(self.tx_symbols):
                self.drive = PINS_FOR[self.tx_symbols[index]]
                return
            self.drive, self.tx_end, self.last_jk = None, c, J
            self.state = self.after_tx
            self.ack_timeout = c + 16 * self.bit
            return

        if self.state in ("idle", "wait_ack"):
            if self.state == "wait_ack" and c > self.ack_timeout:
                self.no_ack += 1
                self.state = "idle"
            if wire == K and self.last_jk == J:
                self.rx_from, self.state = self.state, "rx"
                self.rx_start, self.symbols = c, []
                self.last_jk, self.next_sample = K, c + self.bit / 2
            elif wire in (J, K):
                self.last_jk = wire
            return

        # Receiving: sample mid-bit, re-centre on every J<->K edge
        if wire in (J, K) and wire != self.last_jk:
            self.last_jk, self.next_sample = wire, c + self.bit / 2
        if c >= self.next_sample:
            if wire == SE0:
                self.state = self.rx_from
                self.last_jk = J
                self._packet_done(*decode(self.symbols))
                return
            self.symbols.append(wire)
            self.next_sample += self.bit


async def bus(dut, device):
    """The wires: the chip drives when its OE is on, else the device, else the pulls (J)."""
    while True:
        await FallingEdge(dut.clk)
        oe = dut.uio_oe.value.to_unsigned()
        out = dut.uio_out.value.to_unsigned()
        if (oe >> DP) & 1 or (oe >> DM) & 1:
            dp, dm = (out >> DP) & 1, (out >> DM) & 1
        elif device.drive:
            dp, dm = device.drive
        else:
            dp, dm = 0, 1
        dut.uio_in.value = (dp << DP) | (dm << DM) | 0x02
        wire = SE0 if (dp, dm) == (0, 0) else (J if (dp, dm) == (0, 1) else (K if (dp, dm) == (1, 0) else "SE1"))
        device.step(wire)


# ---- The chip's programs ----
SM1_BASE = 6
DONE, HALT = 21, 30

SM0_PROGRAM = [
    0x6020,  # 0: out x, 32          bit count - 1 (first FIFO word)
    0x7F01,  # 1: out pins, 1 [31]   one bit per 33 cycles, through the helpers
    0x0041,  # 2: jmp x-- 1
    0xE001,  # 3: set pins, 1        EOP
    0xC000,  # 4: irq set 0          tell SM1 to listen
    0x0005,  # 5: jmp 5
]

SM1_PROGRAM = [
    0x80A0,           # 6:  pull block           CRC16 residue for a good packet
    0xA047,           # 7:  mov y, osr
    0x20C0,           # 8:  wait 1 irq 0         SM0 has sent the token
    0xA06B,           # 9:  mov crc, ~null       CRC16 starts at all ones
    0xE004,           # 10: set pins, 0b100      listen
    0xE02F,           # 11: set x, 15            SYNC + PID: not in the CRC
    0x20A1,           # 12: wait 1 pin 1         a bit, or the EOP
    0x00C0 | DONE,    # 13: jmp pin done         EOP seen
    0x4001,           # 14: in pins, 1
    0x004C,           # 15: jmp x-- 12
    0xE006,           # 16: set pins, 0b110      CRC on from here
    0x20A1,           # 17: wait 1 pin 1
    0x00C0 | DONE,    # 18: jmp pin done
    0x4001,           # 19: in pins, 1
    0x0011,           # 20: jmp 17
    0x9F20,           # 21: done: push [31]      the delays add up to the turnaround gap
    0xBF24,           # 22: mov x, crc [31]
    0x1F00 | 0x00A0 | HALT,  # 23: jmp x!=y halt [31]   bad CRC (or a NAK): no ACK
    0xFF00,           # 24: set pins, 0 [31]     stop listening
    0x9FA0,           # 25: pull block [31]      the ACK packet
    0xFF2F,           # 26: set x, 15 [31]
    0x7F01,           # 27: out pins, 1 [31]
    0x005B,           # 28: jmp x-- 27
    0xE001,           # 29: set pins, 1          EOP
    0x0000 | HALT,    # 30: halt: jmp 30
]


def helper_ctrl():
    # enabled, NRZI, low speed, stuff after six 1s, D+ on uio[4], 33 clocks per bit
    return (CHIP_BIT_PERIOD << 16) | (DP << 8) | (6 << 3) | (1 << 2) | (1 << 1) | 1


async def start_host(dut, device, address=5, endpoint=1):
    host = await reset_chip(dut, HALF_PERIOD)
    cocotb.start_soon(bus(dut, device))
    for offset, word in enumerate(SM0_PROGRAM + [0] * (SM1_BASE - len(SM0_PROGRAM)) + SM1_PROGRAM):
        await host.write(ADDR_INSTR + offset, word)

    await host.write(SM0 + PINCTRL, (1 << 26) | (1 << 20) | (9 << 5) | 8)      # SET pin 9, OUT pin 8
    await host.write(SM0 + SHIFTCTRL, (1 << 19) | (1 << 17))                    # LSB first, autopull 32
    await host.write(SM1 + PINCTRL, (3 << 26) | (1 << 20) | (8 << 15) | (9 << 5) | 8)  # SET 9-11, IN/OUT 8
    await host.write(SM1 + SHIFTCTRL, (1 << 19) | (1 << 18) | (1 << 16))        # autopush 32, LSB first
    await host.write(SM1 + EXECCTRL, (10 << 24) | 0x0001F000)                   # jmp pin = 10 (EOP)
    await host.write(SM1 + START_PC, SM1_BASE)
    for sm in (SM0, SM1):
        await host.write(sm + HELPERCTRL, helper_ctrl())
        await host.write(sm + CRC_WIDTH, 16)
        await host.write(sm + CRC_POLY, 0x8005)

    token = token_bytes(PID_IN, address, endpoint)
    await host.write(SM0 + TXF, 31)
    await host.write(SM0 + TXF, token[0] | token[1] << 8 | token[2] << 16 | token[3] << 24)
    await host.write(SM1 + TXF, GOOD_PACKET_RESIDUE)
    await host.write(SM1 + TXF, SYNC | PID_ACK << 8)
    await host.write(ADDR_CTRL, 0x3)
    return host


# The chip's CRC register after a good DATA packet's payload and CRC16
_example = [1, 2, 3]
GOOD_PACKET_RESIDUE = chip_crc_engine(bits_lsb_first(_example + [crc16_usb(_example) & 0xFF, crc16_usb(_example) >> 8]))


async def read_rx(host, count, polls=600):
    words = []
    for _ in range(polls):
        if len(words) == count:
            return words
        if not await host.read(ADDR_FSTAT) & FSTAT_SM1_RX_EMPTY:
            words.append(await host.read(SM1 + RXF))
    assert False, f"got {len(words)} of {count} words: {[hex(w) for w in words]}"


def words_to_bytes(words):
    return [(word >> (8 * i)) & 0xFF for word in words for i in range(4)]


# ---- Tests ----


@cocotb.test()
async def test_model_crcs_match_the_catalogue(dut):
    """The model's CRCs reproduce reveng's published check values, so it isn't checking itself."""
    check = list(b"123456789")
    assert crc5_usb(bits_lsb_first(check)) == 0x19
    assert crc16_usb(check) == 0xB4C8
    # Every good packet leaves the chip's CRC register at the same residue
    assert GOOD_PACKET_RESIDUE == 0x800D, hex(GOOD_PACKET_RESIDUE)
    for payload in ([0] * 8, [0xFF] * 8, list(range(8))):
        crc = crc16_usb(payload)
        assert chip_crc_engine(bits_lsb_first(payload + [crc & 0xFF, crc >> 8])) == 0x800D


@cocotb.test()
@cocotb.parametrize(drift=[0.0, -0.015, 0.015])
async def test_in_transaction_receives_data_and_acks(dut, drift):
    """IN token -> DATA0 + 8 bytes + CRC16 -> ACK from the chip, inside 2-7.5 bit times."""
    payload = [0x00, 0x00, 0x04, 0x05, 0xFF, 0xFF, 0x7E, 0x81]  # keyboard-style report, with runs of ones
    device = LowSpeedDevice(drift=drift)
    device.queue.append(payload)
    host = await start_host(dut, device)

    words = await read_rx(host, 4)  # 3 full words of packet, then the final push of an empty ISR
    data = words_to_bytes(words[:3])
    crc = crc16_usb(payload)
    assert data == [SYNC, PID_DATA0] + payload + [crc & 0xFF, crc >> 8], f"chip received {[hex(b) for b in data]}"

    await ClockCycles(dut.clk, int(20 * REAL_CLOCKS_PER_BIT))
    token, error = device.received[0]
    assert token == token_bytes(PID_IN, 5, 1) and not error, f"device heard {token}"
    assert len(device.acks) == 1, f"device got {len(device.acks)} ACKs ({device.no_ack} timeouts)"
    assert 2 <= device.acks[0] <= 7.5, f"ACK came {device.acks[0]:.2f} bit times after the data"
    assert device.toggle == 1, "the ACK didn't advance the data toggle"


@cocotb.test()
async def test_nak_is_received_and_not_acked(dut):
    device = LowSpeedDevice()  # nothing queued, so it NAKs
    host = await start_host(dut, device)
    word = (await read_rx(host, 1))[0]
    assert word >> 16 == SYNC | PID_NAK << 8, f"chip received {word:#010x}"  # 16 bits sit at the top of the ISR
    await ClockCycles(dut.clk, int(30 * REAL_CLOCKS_PER_BIT))
    assert len(device.received) == 1, "the chip sent something after a NAK"


@cocotb.test()
async def test_corrupted_data_is_not_acked(dut):
    device = LowSpeedDevice(corrupt_crc=True)
    device.queue.append([1, 2, 3, 4, 5, 6, 7, 8])
    host = await start_host(dut, device)
    await read_rx(host, 4)
    await ClockCycles(dut.clk, int(25 * REAL_CLOCKS_PER_BIT))
    assert device.acks == [], "the chip ACKed a packet with a bad CRC16"
    assert device.no_ack == 1 and device.toggle == 0


@cocotb.test()
async def test_token_for_another_device_gets_no_reply(dut):
    device = LowSpeedDevice(address=6)
    device.queue.append([1] * 8)
    host = await start_host(dut, device, address=5)
    await ClockCycles(dut.clk, int(40 * REAL_CLOCKS_PER_BIT))
    assert len(device.received) == 1 and device.received[0][0][1] == PID_IN
    assert device.drive is None and not device.acks
    assert await host.read(ADDR_FSTAT) & FSTAT_SM1_RX_EMPTY, "the chip received a reply nobody sent"
