# SPDX-License-Identifier: Apache-2.0
"""The chip as a full USB low-speed host: SETUP/OUT, bus reset, keep-alive, enumeration.

The MCU (the Python `Mcu` class here) loads one of three program images into
the 32-word instruction memory, depending on the transaction:

  IN image     SM0 sends the token; SM1 listens, checks the CRC16, ACKs good data.
  OUT image    SM0 sends the token, waits out the gap, sends DATA with a CRC16 the
               chip computes and appends; SM1 listens for the handshake.
  RESET image  SM0 drives SE0 straight onto D+/D- (helpers off) for a set time.

SM1 tells the MCU a transaction is over by raising IRQ flag 2. In the IN image it
also pushes ~(bits after the PID) as a last word, so the MCU knows where the packet
ends. Timings are from USB 2.0: 7.1.7.5 (reset), 7.1.7.6 and 11.8.4.1 (suspend,
keep-alive), 7.1.18-19 (gaps, time-outs), 8.3.5 (CRCs), 8.5.3 and 9.4 (control).
The device model is a low-speed HID-style device with its own bit clock.
"""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from test_uart_tx import ADDR_CTRL, ADDR_INSTR, reset_chip
from test_usb import (CHIP_BIT_PERIOD, DM, DP, GOOD_PACKET_RESIDUE, J, K, PID_ACK, PID_DATA0,
                      PID_DATA1, PID_IN, PID_NAK, PINS_FOR, REAL_CLOCKS_PER_BIT, SE0, SYNC,
                      crc5_usb, crc16_usb, decode, encode, helper_ctrl, token_bytes)

HALF_PERIOD = 4
CLOCKS_PER_MS = 50_000               # 50 MHz, as CHIP_BIT_PERIOD assumes
ADDR_FSTAT, ADDR_IRQ = 0x21, 0x22
SM0, SM1 = 0x30, 0x40
TXF, RXF, EXECCTRL, SHIFTCTRL, PINCTRL, START_PC, INSTR = 0, 1, 3, 4, 5, 6, 0xA
HELPERCTRL, CRC_WIDTH, CRC_POLY = 0xB, 0xC, 0xD
FSTAT_SM0_RX_EMPTY, FSTAT_SM1_RX_EMPTY = 1 << 8, 1 << 9
FSTAT_SM0_TX_FULL, FSTAT_SM1_TX_EMPTY = 1 << 16, 1 << 25
IRQ_DONE = 1 << 2

PID_OUT, PID_SETUP, PID_STALL = 0xE1, 0x2D, 0x1E
PID_NAMES = {PID_ACK: "ACK", PID_NAK: "NAK", PID_STALL: "STALL"}

RESET_DETECT = 125                   # 2.5 us of SE0 (TDETRST, 7.1.7.5)
SUSPEND_AFTER = 3 * CLOCKS_PER_MS    # idle for more than 3 ms (7.1.7.6)
TIMEOUT_BITS = 17                    # a device times out between 16 and 18 bit times (7.1.19)


# ---- Program images ----

SM0_PINCTRL = (2 << 26) | (1 << 20) | (9 << 5) | 8           # SET pins 9-10, OUT pin 8, IN base 0
SM1_PINCTRL = (3 << 26) | (1 << 20) | (8 << 15) | (9 << 5) | 8  # SET pins 9-11, IN/OUT pin 8
SHIFT_SEND = (1 << 19) | (1 << 17)                           # LSB first, autopull 32
SHIFT_RECEIVE = (1 << 19) | (1 << 18) | (1 << 16)            # LSB first, autopush 32
HELPERS = [(HELPERCTRL, helper_ctrl()), (CRC_WIDTH, 16), (CRC_POLY, 0x8005)]


def execctrl(top, bottom, jmp_pin=0):
    return (jmp_pin << 24) | (top << 12) | (bottom << 7)


IN_SM0 = [
    0x6020,  # 0: out x, 32           token bits - 1
    0x7F01,  # 1: out pins, 1 [31]    one bit per 33 cycles, through the helpers
    0x0041,  # 2: jmp x-- 1
    0xE001,  # 3: set pins, 1         EOP
    0xC000,  # 4: irq set 0           SM1: listen (wraps to 0 for the next token)
]
IN_SM1_WAIT, IN_SM1_FIN = 7, 27
IN_SM1 = [
    0x80A0,           # 5:  pull block          the CRC16 residue, once
    0xA047,           # 6:  mov y, osr
    0x20C0,           # 7:  wait 1 irq 0        SM0 has sent the token
    0xA06B,           # 8:  mov crc, ~null
    0xE004,           # 9:  set pins, 0b100     listen
    0xE02F,           # 10: set x, 15           SYNC + PID: not in the CRC
    0x20A1,           # 11: bit: wait 1 pin 1   a bit, or the EOP
    0x00C0 | 17,      # 12: jmp pin done
    0x4001,           # 13: in pins, 1
    0x0040 | 11,      # 14: jmp x-- bit
    0xE006,           # 15: set pins, 0b110     CRC on. Runs once: x has wrapped to ~0,
    0x0000 | 11,      # 16: jmp bit             and now counts the bits after the PID
    0x9F20,           # 17: done: push [31]     the delays add up to the turnaround gap
    0x5F20,           # 18: in x, 32 [31]       ~x = bits after the PID (autopushed)
    0xBF24,           # 19: mov x, crc [31]
    0xFF00,           # 20: set pins, 0 [31]    stop listening
    0x9FA0,           # 21: pull block [31]     the ACK, taken even if unused: none is left over
    0x1FA0 | IN_SM1_FIN,  # 22: jmp x!=y fin [31]  bad CRC, NAK or STALL: no ACK
    0xE02F,           # 23: set x, 15
    0x7F01,           # 24: ack: out pins, 1 [31]
    0x0040 | 24,      # 25: jmp x-- ack
    0xE001,           # 26: set pins, 1         EOP
    0xC002,           # 27: fin: irq set 2      tell the MCU (wraps to 7)
]

OUT_SM1_WAIT = 21
OUT_SM0 = [
    0x6020,           # 0:  out x, 32           token bits - 1
    0x7F01,           # 1:  tok: out pins, 1 [31]
    0x0041,           # 2:  jmp x-- tok
    0xFF03,           # 3:  set pins, 0b11 [31] EOP, CRC enable on
    0xFF22,           # 4:  set x, 2 [31]
    0x1F45,           # 5:  gap: jmp x-- gap [31]  first DATA bit 162 clocks after the EOP: ~2.9 bits of J
    0x6020,           # 6:  out x, 32           payload bits (0 for a zero-length packet)
    0xE04F,           # 7:  set y, 15
    0x7F01,           # 8:  hdr: out pins, 1 [31]  SYNC + PID
    0x0088,           # 9:  jmp y-- hdr
    0xA06B,           # 10: mov crc, ~null      CRC16 over the payload only (8.3.5)
    0x0040 | 19,      # 11: next: jmp x-- pay
    0xA02C,           # 12: mov x, ~crc         sent inverted, MSb first (8.3.5)...
    0xA0F1,           # 13: mov osr, ::x        ...so bit-reverse: CRC bit 15 lands at OSR bit 16
    0x6070,           # 14: out null, 16
    0x7F01,           # 15: crc: out pins, 1 [31]
    0x00E0 | 15,      # 16: jmp !osre crc       16 bits, until the OSR is empty
    0xE003,           # 17: set pins, 0b11      EOP
    0xC000,           # 18: irq set 0           SM1: listen for the handshake (wraps to 0)
    0x7E01,           # 19: pay: out pins, 1 [30]  +2 jmps = 33 cycles per bit
    0x0000 | 11,      # 20: jmp next
]
OUT_SM1 = [
    0x20C0,           # 21: wait 1 irq 0
    0xE004,           # 22: set pins, 0b100     listen
    0x20A1,           # 23: bit: wait 1 pin 1
    0x00C0 | 27,      # 24: jmp pin done        run to the EOP: it resets the NRZI decoder
    0x4001,           # 25: in pins, 1
    0x0000 | 23,      # 26: jmp bit
    0x8020,           # 27: done: push          a handshake is 16 bits, at the top of the ISR
    0xE000,           # 28: set pins, 0         stop listening
    0xC002,           # 29: irq set 2           (wraps to 21)
]

RESET_SM0 = [
    0x80A0,  # 0: pull block          SE0 length, in 32-cycle steps
    0xA027,  # 1: mov x, osr
    0xE000,  # 2: set pins, 0         levels first, so no SE1 glitch...
    0xE083,  # 3: set pindirs, 3      ...then drive D+ and D-: SE0
    0x1F44,  # 4: hold: jmp x-- hold [31]
    0xE080,  # 5: set pindirs, 0      release: the device's pull-up brings back J
    0xC002,  # 6: irq set 2
    0x0007,  # 7: jmp 7
]

IMAGES = {
    "in": dict(words=IN_SM0 + IN_SM1, enable=0x3, sm1_preload=[GOOD_PACKET_RESIDUE], config={
        SM0: [(EXECCTRL, execctrl(4, 0)), (SHIFTCTRL, SHIFT_SEND), (PINCTRL, SM0_PINCTRL), (START_PC, 0)] + HELPERS,
        SM1: [(EXECCTRL, execctrl(IN_SM1_FIN, IN_SM1_WAIT, jmp_pin=10)), (SHIFTCTRL, SHIFT_RECEIVE),
              (PINCTRL, SM1_PINCTRL), (START_PC, 5)] + HELPERS}),
    "out": dict(words=OUT_SM0 + OUT_SM1, enable=0x3, sm1_preload=[], config={
        SM0: [(EXECCTRL, execctrl(18, 0)), (SHIFTCTRL, SHIFT_SEND), (PINCTRL, SM0_PINCTRL), (START_PC, 0)] + HELPERS,
        SM1: [(EXECCTRL, execctrl(29, OUT_SM1_WAIT, jmp_pin=10)), (SHIFTCTRL, SHIFT_RECEIVE),
              (PINCTRL, SM1_PINCTRL), (START_PC, OUT_SM1_WAIT)] + HELPERS}),
    "reset": dict(words=RESET_SM0, enable=0x1, sm1_preload=[], config={
        SM0: [(EXECCTRL, execctrl(31, 0)), (SHIFTCTRL, 1 << 19), (PINCTRL, (2 << 26) | (4 << 5)),
              (START_PC, 0), (HELPERCTRL, 0)]}),
}
assert all(len(image["words"]) <= 32 for image in IMAGES.values())


def pack(data):
    """Bytes -> FIFO words, first byte in the low bits (sent first)."""
    data = list(data) + [0] * (-len(data) % 4)
    return [data[i] | data[i + 1] << 8 | data[i + 2] << 16 | data[i + 3] << 24 for i in range(0, len(data), 4)]


def ends_with_pending_stuff(data):
    """True if the bits end in a run of six 1s, so a stuffed 0 must follow before the EOP."""
    ones = 0
    for bit in [(byte >> i) & 1 for byte in data for i in range(8)]:
        ones = 0 if ones == 6 else ones
        ones = ones + 1 if bit else 0
    return ones == 6


# ---- The device ----

DEVICE_DESCRIPTOR = [18, 1, 0x10, 0x01, 0, 0, 0, 8, 0x09, 0x12, 0x01, 0x00, 0x00, 0x01, 0, 0, 0, 1]
CONFIG_DESCRIPTOR = ([9, 2, 34, 0, 1, 1, 0, 0xA0, 50]          # configuration
                     + [9, 4, 0, 0, 1, 3, 1, 1, 0]             # interface: HID boot keyboard
                     + [9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0]  # HID
                     + [7, 5, 0x81, 3, 8, 0, 10])              # endpoint 1 IN, interrupt, 8 bytes


class UsbDevice:
    """A low-speed device: control endpoint 0 and interrupt IN endpoint 1, on its own bit clock.

    It recognises reset (SE0 > 2.5 us), counts keep-alives, suspends after 3 ms idle,
    and answers SETUP/OUT/IN as 8.5.3 and 9.4 describe. It records every packet the
    host sends, with the gap before it measured from the previous SE0-to-J (7.1.18.1).
    """

    def __init__(self, drift=0.0, attached=True):
        self.bit = REAL_CLOCKS_PER_BIT * (1 + drift)
        self.attached = attached
        self.descriptors = {1: DEVICE_DESCRIPTOR, 2: CONFIG_DESCRIPTOR}
        self.address, self.configuration, self.reset_seen = 0, 0, False
        self.ep0 = None                  # the control transfer in progress
        self.ep1_queue, self.ep1_toggle = [], 0
        self.host_packets = []           # dicts: data, error, gap (bit times)
        self.setups, self.out_data, self.timeouts, self.crc_errors = [], [], [], 0
        self.resets, self.keep_alives, self.suspends = [], [], []
        self.drive, self.state, self.expect = None, "idle", None
        self.cycle, self.prev_wire, self.last_jk = 0, J, J
        self.se0_start, self.idle_since, self.last_eop_end = 0, 0, None
        self.suspended, self.packet_eop_due = False, False

    # -- line events --

    def step(self, wire):
        self.cycle += 1
        if not self.attached:
            return  # prev_wire stays J: attaching isn't the end of an SE0
        c, prev = self.cycle, self.prev_wire
        self.prev_wire = wire
        if wire == SE0 and prev != SE0:
            self.se0_start = c
        if wire == SE0 and c - self.se0_start == RESET_DETECT:
            self._reset()
        if prev == SE0 and wire == J:
            self._eop_ended(c, c - self.se0_start)
        if wire != J:
            self.idle_since, self.suspended = c, False
        elif c - self.idle_since > SUSPEND_AFTER and not self.suspended:
            self.suspended = True
            self.suspends.append(c)

        if self.state == "turnaround":
            if self.reply_at is None or c < self.reply_at:
                return
            self.state, self.tx_start, self.packet_eop_due = "tx", c, True
        if self.state == "tx":
            index = int((c - self.tx_start) / self.bit)
            if index < len(self.tx_symbols):
                self.drive = PINS_FOR[self.tx_symbols[index]]
                return
            self.drive, self.state, self.last_jk = None, "idle", J
            self.expect = self.after_tx
            if self.expect:
                self.expect["deadline"] = self.tx_eop_end + TIMEOUT_BITS * self.bit
            return
        if self.state == "idle":
            if self.expect and self.expect["deadline"] and c > self.expect["deadline"]:
                self.timeouts.append(self.expect["kind"])
                self.expect = None
            if wire == K and self.last_jk == J:
                gap = None if self.last_eop_end is None else (c - self.last_eop_end) / self.bit
                self.state, self.rx_gap, self.symbols = "rx", gap, []
                self.last_jk, self.next_sample, self.packet_eop_due = K, c + self.bit / 2, True
            elif wire in (J, K):
                self.last_jk = wire
            return
        # Receiving: sample mid-bit, re-centre on every J<->K edge
        if wire in (J, K) and wire != self.last_jk:
            self.last_jk, self.next_sample = wire, c + self.bit / 2
        if c >= self.next_sample:
            if wire == SE0:
                self.state, self.last_jk = "idle", J
                self._packet_done(*decode(self.symbols))
                return
            self.symbols.append(wire)
            self.next_sample += self.bit

    def _eop_ended(self, c, length):
        self.last_eop_end = c
        if length >= RESET_DETECT:
            self.resets.append(length)
        elif not self.packet_eop_due:
            self.keep_alives.append(length)
        self.packet_eop_due = False
        if self.state == "tx":
            self.tx_eop_end = c
        if self.state == "turnaround" and self.reply_at is None:
            self.reply_at = c + 3 * self.bit  # inside the 2-6.5 bit window (7.1.18.1)
        if self.state == "idle" and self.expect and self.expect["deadline"] is None:
            self.expect["deadline"] = c + TIMEOUT_BITS * self.bit

    def _reset(self):
        self.address, self.configuration, self.reset_seen = 0, 0, True
        self.ep0, self.ep1_toggle, self.expect = None, 0, None
        self.state, self.drive, self.last_jk = "idle", None, J

    # -- packets --

    def _send(self, data, expect=None):
        self.tx_symbols, self.after_tx = encode(data), expect
        self.state, self.reply_at = "turnaround", None

    def _handshake(self, pid):
        self._send([SYNC, pid])

    def _send_data(self, pid, payload, on_ack):
        crc = crc16_usb(payload)
        self._send([SYNC, pid] + list(payload) + [crc & 0xFF, crc >> 8],
                   dict(kind="ack", on_ack=on_ack, deadline=None))

    def _packet_done(self, data, error):
        self.host_packets.append(dict(data=data, error=error, gap=self.rx_gap))
        expect, self.expect = self.expect, None
        if error or len(data) < 2 or data[0] != SYNC or (data[1] >> 4) != (~data[1] & 0xF):
            return  # a corrupted packet gets no reply (8.4.6)
        pid = data[1]
        if expect and expect["kind"] == "ack":
            if pid == PID_ACK:
                expect["on_ack"]()
            return
        if expect and expect["kind"] == "data":
            if pid in (PID_DATA0, PID_DATA1):
                self._data_packet(expect["token"], expect["ep"], pid, data[2:])
            return
        if pid in (PID_IN, PID_OUT, PID_SETUP) and len(data) == 4:
            value = data[2] | data[3] << 8
            if crc5_usb([(value >> i) & 1 for i in range(11)]) != value >> 11:
                return
            address, ep = value & 0x7F, (value >> 7) & 0xF
            if not self.reset_seen or address != self.address or ep not in (0, 1):
                return
            if pid == PID_IN:
                self._in(ep)
            else:
                self.expect = dict(kind="data", token=pid, ep=ep, deadline=None)

    def _data_packet(self, token, ep, pid, rest):
        payload = rest[:-2]
        if len(rest) < 2 or crc16_usb(payload) != (rest[-2] | rest[-1] << 8):
            self.crc_errors += 1
            return  # no handshake
        if token == PID_SETUP:
            if ep == 0 and pid == PID_DATA0 and len(payload) == 8:
                self._handshake(PID_ACK)  # a SETUP is always ACKed (8.5.3)
                self._setup(payload)
            return
        self.out_data.append((pid, payload))
        stage = self.ep0 and self.ep0.get("stage")
        if ep == 0 and stage in ("data_in", "status_out") and pid == PID_DATA1 and not payload:
            self._handshake(PID_ACK)  # status stage of a control read
            self.ep0 = None
        else:
            self._handshake(PID_STALL)

    def _setup(self, request):
        self.setups.append(request)
        kind, number = request[0], request[1]
        value, length = request[2] | request[3] << 8, request[6] | request[7] << 8
        if (kind, number) == (0x80, 6) and (value >> 8) in self.descriptors:  # GET_DESCRIPTOR
            data = self.descriptors[value >> 8][:length]
            self.ep0 = dict(stage="data_in", data=data, offset=0, toggle=1, length=length)
        elif (kind, number) == (0x00, 5):  # SET_ADDRESS: takes effect after the status stage
            self.ep0 = dict(stage="status_in", done=lambda: setattr(self, "address", value & 0x7F))
        elif (kind, number) == (0x00, 9):  # SET_CONFIGURATION
            self.ep0 = dict(stage="status_in", done=lambda: setattr(self, "configuration", value))
        else:
            self.ep0 = dict(stage="stall")

    def _in(self, ep):
        if ep == 1:
            if not self.configuration:
                self._handshake(PID_STALL)
            elif self.ep1_queue:
                self._send_data(PID_DATA1 if self.ep1_toggle else PID_DATA0, self.ep1_queue[0], self._ep1_acked)
            else:
                self._handshake(PID_NAK)
            return
        transfer = self.ep0
        if transfer is None:
            self._handshake(PID_NAK)
        elif transfer["stage"] == "data_in":
            chunk = transfer["data"][transfer["offset"]:transfer["offset"] + 8]
            pid = PID_DATA1 if transfer["toggle"] else PID_DATA0
            self._send_data(pid, chunk, lambda: self._ep0_chunk_acked(len(chunk)))
        elif transfer["stage"] == "status_in":
            self._send_data(PID_DATA1, [], self._ep0_status_acked)
        else:
            self._handshake(PID_STALL)

    def _ep0_chunk_acked(self, size):
        transfer = self.ep0
        transfer["offset"] += size
        transfer["toggle"] ^= 1
        if size < 8 or transfer["offset"] >= transfer["length"]:
            transfer["stage"] = "status_out"

    def _ep0_status_acked(self):
        self.ep0["done"]()
        self.ep0 = None

    def _ep1_acked(self):
        self.ep1_queue.pop(0)
        self.ep1_toggle ^= 1


async def bus(dut, device):
    """Each wire: the chip if it drives that pin, else the device, else the pulls.
    Attached, D- is pulled up (low speed); unattached, both are pulled down: SE0."""
    while True:
        await FallingEdge(dut.clk)
        oe, out = dut.uio_oe.value.to_unsigned(), dut.uio_out.value.to_unsigned()
        drive = device.drive
        dp = (out >> DP) & 1 if (oe >> DP) & 1 else (drive[0] if drive else 0)
        dm = (out >> DM) & 1 if (oe >> DM) & 1 else (drive[1] if drive else int(device.attached))
        if drive and (oe >> DP) & 3:
            device.collisions = getattr(device, "collisions", 0) + 1
        dut.uio_in.value = (dp << DP) | (dm << DM) | 0x02
        device.step(SE0 if (dp, dm) == (0, 0) else (J if (dp, dm) == (0, 1) else (K if (dp, dm) == (1, 0) else "SE1")))


# ---- The MCU ----

class Mcu:
    """What the MCU firmware does, over the chip's SPI host interface."""

    def __init__(self, dut, host):
        self.dut, self.host, self.image = dut, host, None

    async def load(self, name):
        """Swap in a program image: SMs off, program, config, FIFO preload, SMs on."""
        if self.image == name:
            return
        image = IMAGES[name]
        await self.host.write(ADDR_CTRL, 0)
        for offset, word in enumerate(image["words"]):
            await self.host.write(ADDR_INSTR + offset, word)
        for sm, registers in image["config"].items():
            for offset, value in registers:
                await self.host.write(sm + offset, value)
        await self.host.write(ADDR_IRQ, 0xFF)
        for word in image["sm1_preload"]:
            await self.host.write(SM1 + TXF, word)
        await self.host.write(ADDR_CTRL, image["enable"])
        self.image = name

    async def force(self, sm, *instructions):
        for instruction in instructions:
            await self.host.write(sm + INSTR, instruction)

    async def _send(self, words):
        """SM0 off while the first 4 words go in, so a packet never waits on the FIFO mid-bit."""
        await self.host.write(ADDR_CTRL, 0x2)
        for word in words[:4]:
            await self.host.write(SM0 + TXF, word)
        await self.host.write(ADDR_CTRL, 0x3)
        for word in words[4:]:
            while await self.host.read(ADDR_FSTAT) & FSTAT_SM0_TX_FULL:
                pass
            await self.host.write(SM0 + TXF, word)

    async def _collect(self, polls=40):
        """SM1's words until it raises IRQ 2, or None if it never does."""
        words = []
        for _ in range(polls):
            if not await self.host.read(ADDR_FSTAT) & FSTAT_SM1_RX_EMPTY:
                words.append(await self.host.read(SM1 + RXF))
            elif await self.host.read(ADDR_IRQ) & IRQ_DONE:
                while not await self.host.read(ADDR_FSTAT) & FSTAT_SM1_RX_EMPTY:
                    words.append(await self.host.read(SM1 + RXF))
                await self.host.write(ADDR_IRQ, IRQ_DONE)
                return words
        return None

    async def in_transaction(self, address, ep):
        """-> ('DATA0' | 'DATA1', payload), ('NAK',) / ('STALL',), or None on a time-out."""
        await self.load("in")
        if await self.host.read(ADDR_FSTAT) & FSTAT_SM1_TX_EMPTY:
            await self.host.write(SM1 + TXF, SYNC | PID_ACK << 8)  # the ACK SM1 sends for good data
        token = token_bytes(PID_IN, address, ep)
        await self._send([31] + pack(token))
        words = await self._collect()
        if words is None:
            # No reply: stop listening, drop the unused ACK and any partial bits, wait again
            await self.force(SM1, 0xE000, 0x8080, 0xA0C3, IN_SM1_WAIT)
            return None
        count = ~words[-1] & 0xFFFFFFFF
        total = 16 + count if count < 0x10000 else 15 - words[-1]  # an EOP inside SYNC + PID
        bits = [(w >> b) & 1 for w in words[:total // 32] for b in range(32)]
        if total % 32:
            bits += [(words[total // 32] >> (32 - total % 32 + j)) & 1 for j in range(total % 32)]
        data = [sum(bits[i + j] << j for j in range(8)) for i in range(0, len(bits) - 7, 8)]
        assert len(words) == total // 32 + 2, f"{len(words)} words for {total} bits"
        assert data[0] == SYNC, f"SYNC received as {data[0]:#04x}"
        pid = data[1]
        if pid in (PID_DATA0, PID_DATA1):
            payload = data[2:-2]
            assert crc16_usb(payload) == data[-2] | data[-1] << 8, "the chip took a bad packet"
            return ("DATA0" if pid == PID_DATA0 else "DATA1", payload)
        return (PID_NAMES.get(pid, hex(pid)),)

    async def out_transaction(self, token_pid, address, ep, data_pid, payload):
        """SETUP or OUT, then DATA with the chip's CRC16. -> 'ACK' / 'NAK' / 'STALL', or None."""
        await self.load("out")
        token = token_bytes(token_pid, address, ep)
        await self._send([31] + pack(token) + [8 * len(payload)] + pack([SYNC, data_pid] + list(payload)))
        words = await self._collect()
        if words is None:
            await self.force(SM1, 0xE000, 0xA0C3, OUT_SM1_WAIT)
            return None
        handshake = words[0] >> 16  # 16 bits sit at the top of the ISR
        assert handshake & 0xFF == SYNC, hex(words[0])
        return PID_NAMES.get(handshake >> 8, hex(handshake >> 8))

    async def keep_alive(self):
        """A bare low-speed EOP (11.8.4.1): SM0 writes the helper EOP pin with nothing to send."""
        if self.image not in ("in", "out"):
            await self.load("in")
        await self.force(SM0, 0xE001)  # set pins, 1

    async def wait_ms(self, ms, keep_alive=True):
        for _ in range(ms):
            if keep_alive:
                await self.keep_alive()
            await ClockCycles(self.dut.clk, CLOCKS_PER_MS - (400 if keep_alive else 0))

    async def line_state(self):
        """(D+, D-) through SM0: mov isr, pins ; push."""
        await self.force(SM0, 0xA0C0, 0x8020)
        while await self.host.read(ADDR_FSTAT) & FSTAT_SM0_RX_EMPTY:
            pass
        pins = await self.host.read(SM0 + RXF)
        return (pins >> DP) & 1, (pins >> DM) & 1

    async def bus_reset(self, ms):
        await self.load("reset")
        await self.host.write(SM0 + TXF, round(ms * CLOCKS_PER_MS / 32) - 1)
        await ClockCycles(self.dut.clk, int(ms * CLOCKS_PER_MS))
        while not await self.host.read(ADDR_IRQ) & IRQ_DONE:
            pass
        await self.host.write(ADDR_IRQ, IRQ_DONE)

    # -- control transfers (8.5.3) --

    async def _retry(self, transaction, *args, tries=20):
        for _ in range(tries):
            result = await transaction(*args)
            if result not in (None, "NAK", ("NAK",)):
                return result
        assert False, f"{transaction.__name__}{args}: no answer after {tries} tries"

    async def control_read(self, address, request):
        """SETUP, IN data stage (DATA1, DATA0, ...), then a zero-length OUT DATA1 status."""
        assert await self._retry(self.out_transaction, PID_SETUP, address, 0, PID_DATA0, request) == "ACK"
        length, data, toggle = request[6] | request[7] << 8, [], "DATA1"
        while True:
            result = await self._retry(self.in_transaction, address, 0)
            assert result[0] in ("DATA0", "DATA1"), f"data stage got {result}"
            if result[0] == toggle:  # a repeat (our ACK was lost) is ACKed but dropped
                data += result[1]
                toggle = "DATA0" if toggle == "DATA1" else "DATA1"
                if len(result[1]) < 8 or len(data) >= length:
                    break
        assert await self._retry(self.out_transaction, PID_OUT, address, 0, PID_DATA1, []) == "ACK"
        return data

    async def control_write(self, address, request):
        """SETUP with no data stage, then an IN status stage: a zero-length DATA1."""
        assert await self._retry(self.out_transaction, PID_SETUP, address, 0, PID_DATA0, request) == "ACK"
        assert await self._retry(self.in_transaction, address, 0) == ("DATA1", [])


async def start(dut, device):
    host = await reset_chip(dut, HALF_PERIOD)
    cocotb.start_soon(bus(dut, device))
    return Mcu(dut, host)


def get_descriptor(kind, length):
    return [0x80, 6, 0, kind, 0, 0, length & 0xFF, length >> 8]


# ---- Tests ----

@cocotb.test()
async def test_setup_transaction_is_acked(dut):
    """SETUP + DATA0: the device gets both packets intact, with the gap and CRC16 the spec asks for."""
    device = UsbDevice()
    mcu = await start(dut, device)
    await mcu.bus_reset(0.1)  # short: the device may take > 2.5 us of SE0 as a reset (7.1.7.5)
    request = get_descriptor(1, 18)
    assert await mcu.out_transaction(PID_SETUP, 0, 0, PID_DATA0, request) == "ACK"

    token, data = device.host_packets[-2:]
    crc = crc16_usb(request)
    assert token["data"] == token_bytes(PID_SETUP, 0, 0) and not token["error"]
    assert data["data"] == [SYNC, PID_DATA0] + request + [crc & 0xFF, crc >> 8], f"device heard {data['data']}"
    assert not data["error"]
    assert 2 <= data["gap"] < 16, f"DATA came {data['gap']:.2f} bit times after the token"
    assert device.setups == [request]


@cocotb.test()
async def test_out_data_crc_for_every_length(dut):
    """The chip's appended CRC16 matches CRC-16/USB for payloads of 0 to 8 bytes."""
    device = UsbDevice()
    mcu = await start(dut, device)
    await mcu.bus_reset(0.1)
    device.ep0 = dict(stage="status_out")  # so the device takes OUTs to endpoint 0
    for length in range(9):
        payload = [(37 * i + length) & 0xFF for i in range(length)]
        device.ep0 = dict(stage="status_out")
        result = await mcu.out_transaction(PID_OUT, 0, 0, PID_DATA1, payload)
        packet = device.host_packets[-1]
        assert not packet["error"], f"{length} bytes: stuffing error"
        crc = crc16_usb(payload)
        assert packet["data"] == [SYNC, PID_DATA1] + payload + [crc & 0xFF, crc >> 8], f"{length} bytes"
        assert result == ("ACK" if length == 0 else "STALL"), f"{length} bytes: {result}"
    assert device.crc_errors == 0


@cocotb.test()
async def test_no_reply_times_out_and_recovers(dut):
    """A SETUP to an address nobody has: the MCU times out, recovers SM1, and the next one works."""
    device = UsbDevice()
    mcu = await start(dut, device)
    await mcu.bus_reset(0.1)
    assert await mcu.out_transaction(PID_SETUP, 9, 0, PID_DATA0, get_descriptor(1, 18)) is None
    assert await mcu.in_transaction(9, 0) is None
    assert await mcu.out_transaction(PID_SETUP, 0, 0, PID_DATA0, get_descriptor(1, 18)) == "ACK"
    assert await mcu.in_transaction(0, 0) == ("DATA1", DEVICE_DESCRIPTOR[:8])


@cocotb.test()
async def test_stuffed_bit_before_eop(dut):
    """When a packet's last six bits are 1s, the stuffed 0 still goes out before the
    EOP (8.3.5): the EOP write waits for it. Payload 0xDC 00.. makes the CRC16 end that way."""
    device = UsbDevice()
    mcu = await start(dut, device)
    await mcu.bus_reset(0.1)
    payload = [0xDC] + [0] * 7
    crc = crc16_usb(payload)
    packet = [SYNC, PID_DATA0] + payload + [crc & 0xFF, crc >> 8]
    assert ends_with_pending_stuff(packet)
    assert await mcu.out_transaction(PID_SETUP, 0, 0, PID_DATA0, payload) == "ACK"
    assert device.host_packets[-1]["data"] == packet, "the DATA packet didn't arrive"
    assert not device.host_packets[-1]["error"], "the device saw six 1s and then the EOP: stuffing error"


@cocotb.test()
async def test_cut_off_packet_leaves_no_trace(dut):
    """The MCU stops SM1 listening partway through the device's DATA, at several points.
    The next IN must receive the repeated packet intact: the NRZI decoder and un-stuffer
    must not carry the cut packet's line level or run of 1s into it."""
    device = UsbDevice()
    mcu = await start(dut, device)
    await mcu.bus_reset(0.1)
    device.configuration = 1
    payload = [0xFF, 0x00, 0xFF, 0x0F, 0xF0, 0x55, 0xFE, 0x7F]
    for cut_bits in (44, 50, 57, 63, 70, 76, 83, 89):
        device.ep1_queue, device.ep1_toggle = [payload], 0
        await mcu.load("in")
        if await mcu.host.read(ADDR_FSTAT) & FSTAT_SM1_TX_EMPTY:
            await mcu.host.write(SM1 + TXF, SYNC | PID_ACK << 8)
        await mcu._send([31] + pack(token_bytes(PID_IN, 0, 1)))
        await ClockCycles(dut.clk, int(cut_bits * CHIP_BIT_PERIOD))
        await mcu.force(SM1, 0xE000)  # set pins, 0: stop listening mid-packet
        await ClockCycles(dut.clk, int(150 * CHIP_BIT_PERIOD))  # the device gives up on its ACK
        await mcu.force(SM1, 0x8080, 0xA0C3, IN_SM1_WAIT)  # recover, as after a time-out
        while not await mcu.host.read(ADDR_FSTAT) & FSTAT_SM1_RX_EMPTY:
            await mcu.host.read(SM1 + RXF)
        assert await mcu.in_transaction(0, 1) == ("DATA0", payload), f"after a cut at bit {cut_bits}"


@cocotb.test()
async def test_attach_and_bus_reset(dut):
    """Attach shows as D- high (low speed). Reset is SE0 for at least 10 ms (TDRST), then J."""
    device = UsbDevice(attached=False)
    mcu = await start(dut, device)
    await mcu.load("reset")
    assert await mcu.line_state() == (0, 0), "nothing attached: both lines pulled down"
    device.attached = True
    await ClockCycles(dut.clk, 10)
    assert await mcu.line_state() == (0, 1), "a low-speed device pulls D- up"

    await mcu.bus_reset(10)
    assert len(device.resets) == 1 and device.reset_seen
    assert device.resets[0] >= 10 * CLOCKS_PER_MS, f"SE0 lasted {device.resets[0] / CLOCKS_PER_MS:.3f} ms"
    assert device.resets[0] < 10.1 * CLOCKS_PER_MS
    assert await mcu.line_state() == (0, 1), "the chip let go after the reset"


@cocotb.test()
async def test_keep_alive_stops_suspend(dut):
    """One keep-alive per 1 ms frame keeps the device awake; without them it suspends after 3 ms."""
    device = UsbDevice()
    mcu = await start(dut, device)
    await mcu.bus_reset(0.1)
    await mcu.load("in")
    await mcu.wait_ms(6)
    assert not device.suspends, "suspended despite keep-alives"
    assert len(device.keep_alives) == 6
    for length in device.keep_alives:  # a low-speed EOP's SE0: 1.25-1.5 us (TLEOPT)
        assert 1.25 * 50 <= length <= 1.5 * 50, f"keep-alive SE0 of {length} clocks"
    await mcu.wait_ms(4, keep_alive=False)
    assert len(device.suspends) == 1, "no keep-alives for 4 ms, but the device didn't suspend"


@cocotb.test()
async def test_enumeration(dut):
    """Reset, GET_DESCRIPTOR at address 0, SET_ADDRESS, read both descriptors, SET_CONFIGURATION,
    then read a report from the interrupt endpoint. To keep the simulation short, the reset
    is 0.1 ms and the recovery 2 ms instead of 10 ms each (test_attach_and_bus_reset checks
    the real reset length), and the 100 ms attach debounce (TATTDB) is left out."""
    device = UsbDevice(drift=0.01)
    device.ep1_queue.append([0, 0, 0x04, 0, 0, 0, 0, 0])  # 'a' pressed
    mcu = await start(dut, device)
    await mcu.load("reset")
    assert await mcu.line_state() == (0, 1)
    await mcu.bus_reset(0.1)
    await mcu.wait_ms(2)  # reset recovery (TRSTRCY is 10 ms), with keep-alives

    assert await mcu.control_read(0, get_descriptor(1, 18)) == DEVICE_DESCRIPTOR
    await mcu.control_write(0, [0x00, 5, 7, 0, 0, 0, 0, 0])  # SET_ADDRESS 7
    assert device.address == 7
    await mcu.wait_ms(2)  # SET_ADDRESS recovery (9.2.6.3)
    assert await mcu.control_read(7, get_descriptor(1, 18)) == DEVICE_DESCRIPTOR
    config = await mcu.control_read(7, get_descriptor(2, 9))
    total = config[2] | config[3] << 8
    assert await mcu.control_read(7, get_descriptor(2, total)) == CONFIG_DESCRIPTOR
    await mcu.control_write(7, [0x00, 9, 1, 0, 0, 0, 0, 0])  # SET_CONFIGURATION 1
    assert device.configuration == 1

    assert await mcu._retry(mcu.in_transaction, 7, 1) == ("DATA0", [0, 0, 0x04, 0, 0, 0, 0, 0])
    assert await mcu.in_transaction(7, 1) == ("NAK",)
    assert not device.suspends and not device.crc_errors and not device.timeouts
    assert not any(p["error"] for p in device.host_packets), "the device saw a stuffing error"
    assert not getattr(device, "collisions", 0), "chip and device drove the bus at once"
    data_gaps = [p["gap"] for p in device.host_packets if p["data"][1] in (PID_DATA0, PID_DATA1)]
    ack_gaps = [p["gap"] for p in device.host_packets if p["data"][1] == PID_ACK]
    dut._log.info(f"{len(device.host_packets)} host packets; DATA after token {min(data_gaps):.2f}-"
                  f"{max(data_gaps):.2f} bit times, ACK after data {min(ack_gaps):.2f}-{max(ack_gaps):.2f}")
    for packet in device.host_packets:
        if packet["data"][1] == PID_ACK:  # the host's handshake after the device's data (7.1.18.1)
            assert 2 <= packet["gap"] <= 7.5, f"ACK {packet['gap']:.2f} bit times after the data"
