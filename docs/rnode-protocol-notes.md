# RNode protocol notes (for the RNode-compatible mode, USB only)

Sources read: markqvist/RNode_Firmware (Framing.h, RNode_Firmware.ino, Utilities.h,
Config.h) and markqvist/Reticulum (RNS/Interfaces/RNodeInterface.py).

## KISS framing
FEND 0xC0, FESC 0xDB, TFEND 0xDC, TFESC 0xDD. Frame = FEND cmd payload FEND,
payload bytes escaped (FEND -> FESC TFEND, FESC -> FESC TFESC).

## Commands Reticulum uses (host -> device, device must reply as noted)
| cmd | byte | host sends | device replies |
|---|---|---|---|
| DATA | 0x00 | packet (<= 508 bytes) | (transmits) |
| FREQUENCY | 0x01 | u32 BE Hz (0 = query) | echo u32 BE, escaped |
| BANDWIDTH | 0x02 | u32 BE Hz (0 = query) | echo u32 BE, escaped |
| TXPOWER | 0x03 | u8 dBm (0xFF = query) | echo u8 (clamped to 22 on SX1262) |
| SF | 0x04 | u8 (0xFF = query) | echo u8 (clamped 5..12) |
| CR | 0x05 | u8 5..8 (0xFF = query) | echo u8 |
| RADIO_STATE | 0x06 | 0x00 off / 0x01 on / 0xFF query | u8 radio_online |
| DETECT | 0x08 | 0x73 | 0x46 |
| IMPLICIT | 0x09 | u8 frame length (0 = explicit header) | echo u8; implicit header, fixed length incl. the RNode header byte |
| LEAVE | 0x0A | 0xFF | none |
| ST_ALOCK / LT_ALOCK | 0x0B / 0x0C | u16 BE, percent*100 (0 = off) | echo u16 BE |
| PROMISC | 0x0E | 0x01 on / 0x00 off | echo u8; on = frames to/from air raw (no header, no split, max 255) |
| READY | 0x0F | query | 0x01 if queue not full |
| FW_VERSION | 0x50 | 0x00 | 2 bytes maj, min — Reticulum needs >= 1.52 (official fw: 1.86) |
| PLATFORM | 0x48 | 0x00 | 0x70 nRF52 / 0x80 ESP32 |
| MCU | 0x49 | 0x00 | 0x71 nRF52 / 0x81 ESP32 |
| BOARD | 0x47 | 0x00 | 0x32 (homebrew) |
| ROM_READ | 0x51 | 0x00 | 200-byte EEPROM image: product 0xF0, model 0xFE, hw rev, serial, made, MD5 checksum, signature (unsigned), info lock 0x73, TNC config (sf, cr, txp, bw, freq, 0x73) |
| CONF_DELETE | 0x54 | — | ignored (KISS mode always starts with the saved settings) |
| CONF_SAVE | 0x53 | — | save current radio settings as the board's (used when KISS mode starts) |
| RESET | 0x55 | 0xF8 | (reboots) |
| ERROR | 0x90 | — | device->host: 0x01 init radio, 0x02 TX failed, 0x04 queue full |

Detect bundle from Reticulum (one write):
`C0 08 73 C0 50 00 C0 48 00 C0 49 00 C0`

Reticulum then sends freq, bw, txpower, sf, cr, st/lt alock (if configured), radio state ON,
waits ~0.25 s, and requires echoed bw, txpower, sf and state to match exactly
(freq within 100 Hz). Mismatch -> interface aborts.

## Statistics (device -> host, unasked)
STAT_RX 0x21 / STAT_TX 0x22: u32 BE packet counters, on request.
STAT_CHTM 0x25 every ~1 s: airtime short/long, channel load short/long (u16 BE, %*100),
RSSI, noise floor, interference (u8, dBm+157; 0xFF = none).
STAT_PHYPRM 0x26 on config change: symbol time us, symbol rate, preamble symbols,
preamble ms, CSMA slot ms, DIFS ms (u16 BE each).
STAT_BAT 0x27 every 5 s: state (0 unknown, 1 discharging, 2 charging, 3 charged), percent.
STAT_CSMA 0x28 when the contention band changes: band, first slot, last slot.
STAT_TEMP 0x29 every 5 s: deg C + 120.
loratool: RSSI sampled once per second (RNode: every 3 ms); channel load = airtime of
decoded frames (RNode: signal-detect samples); battery state always 0.

## Received packet -> host
In this order: `C0 23 <rssi+157 as u8, escaped> C0`, `C0 24 <snr raw i8 quarter dB, escaped> C0`,
then `C0 00 <payload escaped> C0`.

## Over-the-air format (non-promiscuous)
Every LoRa frame starts with a 1-byte header: high nibble random sequence
(`random(256) & 0xF0`), low nibble flags, FLAG_SPLIT = 0x01.
Packets with size > 254 are split: frame 1 = header + first 254 bytes, frame 2 =
header (same) + rest. Receiver: split flag + new seq -> start buffer; same seq -> append,
deliver; non-split -> deliver directly (discarding any half split). Header is stripped
before delivering to the host. Explicit header, CRC on, sync 0x1424 (0x12).
loratool: a same-seq frame with the same data as frame 1 is ignored: it's a copy from a
repeater, or the packet sent again after frame 2 was lost. The two halves aren't numbered, so
a 508-byte packet with two equal halves looks the same and is lost. Kept on purpose: rare
(Reticulum packets are max 500 bytes and mostly encrypted). A blind repeater also drops the
second frame of such a packet, as a duplicate.

## Airtime locks
Airtime in 7.5 s bins over 1 h (480 bins). Short-term = (current + previous bin) / 15 s,
long-term = sum of bins / 3600 s. Locked while either >= its limit; the TX queue is held
(packets wait, not dropped). Official fw: `add_airtime`/`update_airtime`, `tx_queue_handler`.

## Preamble
symbols = max(18, ceil(24 ms / symbol_time_ms)); if bitrate > LORA_FAST_THRESHOLD_BPS the
24 ms target is reduced by 18 ms. (SF8/62.5 kHz -> 18 symbols.)

## Design decisions agreed
- USB and BLE (Nordic UART Service). Board console must switch to a pure binary KISS mode (no logs/shell
  text) while in RNode mode.
