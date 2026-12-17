Instead of having instructions to do everything we make paramterizable nrzi decoding and bit stuffing
hardware helpers

## Status (December 2026)

A USB low-speed host works in simulation (`test/test_usb_host.py`, 8 tests). It handles:

- IN transactions
- SETUP and OUT, with the CRC16 appended on chip
- time-outs and recovery
- attach detection and bus reset
- keep-alive
- a full enumeration against a device model with its own clock

The device model's measured gaps were DATA 2.85 bit times after the token and ACK 4.34–4.37 bit times after the data. The spec allows up to 7.5 bit times (USB 2.0 7.1.18.1).

## Helper pins

The PIO program uses virtual pins 8 to 12 when `HELPERCTRL[0]` is set:

| Pin | Write | Read |
| --- | --- | --- |
| 8 | send a bit (through the stuffer and NRZI) | received bit (after NRZI and unstuffing) |
| 9 | 1 = send EOP; from idle, a bare EOP (keep-alive) | bit ready, or EOP |
| 10 | CRC enable | EOP seen |
| 11 | listen | packet in progress |
| 12 | — | stuffing error |

`mov crc, <src>` loads the CRC and `mov <dst>, crc` reads it. These use MOV codes 011 (destination) and 100 (source), which the RP2040 leaves reserved.

## Programs (`programs/usb_host.pio`)

SM0 sends and SM1 receives. Both directions don't fit in 32 words, so the MCU loads one image for each kind of transaction:

- `usb_token` + `usb_in_receive`: IN, 28 words
- `usb_out_send` + `usb_out_receive`: SETUP/OUT, 30 words
- `usb_bus_reset`: drives SE0 for a count from the FIFO

**CRC16 on send:** the CRC is sent inverted and MSb first (USB 2.0 8.3.5). OUT shifts right, so `::` bit-reverses the CRC first:

```
mov x, ~crc
mov osr, ::x
out null, 16
crc_bit: out pins, 1
jmp !osre crc_bit
```

## Bugs found by the host tests (fixed, each has a planted-bug check)

- **Stuffed bit before EOP:** a stuffed bit still pending when the EOP was written got dropped, but stuffing applies right to the end of the packet. The EOP write now waits, and the stuffed bit goes out first.
- **Cut-off packet:** a packet cut off by the SM left a stale NRZI level in the decoder. The decoder and unstuffer now reset whenever listen is off.
- **Keep-alive:** writing EOP from idle did nothing. It now sends a bare EOP, which is the keep-alive.

