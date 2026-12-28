# e32bridge: a LilyGO TTGO LoRa board as an Ebyte E32

`e32bridge.ino` makes a LilyGO TTGO LoRa for Arduino Uno (ATmega328P, SX1278, 433 MHz) talk to Ebyte E32 modules (E32-TTL-100 / E32-433T20D) in transparent mode. The receiver's compact corrections (`--compact-out` / `--compact-in`, gui/COMPACT.md) can then go from the TTGO to any number of E32s, or the other way.

- **Bytes written to its USB port** (57600 8N1) go out as E32 packets of up to 58 bytes.
- **E32 packets it hears** are decoded and their data written to the USB port.
- It's half duplex: it listens whenever it isn't sending.

## Settings it must share with the E32s

It's set for the E32 as it's configured here (11 Dec 2026): channel 23 (433 MHz), **air rate 1.2k, FEC off**, address 0. Write that to an E32 in sleep mode (M0 = M1 = 1) as `C0 00 00 19 17 40`. M0 and M1 then go back to GND for normal mode.

Defaults, and the `#E32` commands that change them (see below):

| | default | command |
|---|---|---|
| spreading factor, bandwidth | SF11, 250 kHz (the E32's 1.2k) | `#E32 AIR 11 8 23 0` |
| channel | 23 = 433 MHz (410 + channel) | (same) |
| FEC | off | (same; FEC on only receives) |
| power | 14 dBm (25 mW) | `#E32 PWR n` |

- **0.3k with FEC on** is `#E32 AIR 12 7 23 1`, receive only.
- **Power:** at 17 dBm the board hung on long sends, probably its USB supply. 14 dBm is clean, and it's about New Zealand's licence-free limit at 433 MHz.

## The E32's air format (worked out with this board, 11 Dec 2026; E32 firmware version byte 0x44)

- **LoRa:** 410 + channel MHz, coding rate 4/5, sync word 0x12, explicit header, no LoRa CRC, **low data rate optimise on**.
  - 0.3k = SF12 at 125 kHz.
  - 1.2k = SF11 at 250 kHz.
  - The other air rates aren't measured yet.
- **The packet:** `[len, h, addr hi, addr lo, data[len] XOR K, check]`.
  - In `len`, bit 7 means the data is run-length coded as (value, count) pairs. The E32 does that when it's shorter.
  - `K = ((h + 0x99) XOR 0x03) & 0xFF`.
  - `check` makes the sum of all the bytes 0 mod 256.
  - `h` is `0x1A*len - 0x19`; the E32's own varies a little with the data, and the E32 accepts this one.
- **With FEC on:** each bit of that is sent as a pair (1 = `10`, 0 = `01`, MSB first), followed by 2 bytes that look like a CRC. That CRC isn't worked out yet, so the bridge can only receive with FEC on.
- **Ebyte's "encryption"** is the XOR with K, and its **"compression"** is the run-length coding.

## Tested (11 Dec 2026, on a bench, the E32 on the mini PC)

| | result |
|---|---|
| TTGO → E32, 1.2k FEC off | 2400 bytes at 50 B/s and 3000 bytes at 75 B/s, identical, none lost |
| E32 → TTGO, 1.2k FEC off | 600 bytes identical |
| E32 → TTGO, 0.3k FEC on | 1180 bytes identical |

The ceiling at 1.2k is about 78 B/s, so give the compact link about **65 B/s**. In the GUI: Settings, Base station, Radio, Link capacity, "Bytes a second".

## Building and uploading

With arduino-cli and the `arduino:avr` core. The board has the old Nano bootloader, which uploads at 57600:

```
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old e32bridge
arduino-cli upload -p COM53 --fqbn arduino:avr:nano:cpu=atmega328old e32bridge
```

Pins: SX1278 NSS on D10, RST on D9 (SPI on D11–D13).

## Commands

Commands are a text line starting `#E32 `, sent only when nothing is waiting to go out. They aren't sent on air; anything else starting `#` is data.

- `#E32 STAT`: counts.
- `#E32 AIR sf bw ch fec`: the bw code is 7 = 125 kHz, 8 = 250, 9 = 500.
- `#E32 PWR dbm`: 2 to 17.
