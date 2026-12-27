# KISS mode, RNode mode and "TNC mode"

The USB console has three states:

1. **Logs**: text logs out; input is ignored until a KISS frame arrives (there is no shell).
2. **KISS**: entered on the first complete KISS frame. Frames go on air exactly as the
   program sends them, no extra bytes (up to 255), and received frames reach it unchanged,
   like any KISS modem, and only data frames are sent to the program (no RNode status
   frames). The radio uses the saved settings. KISS SetHardware (`0x06`)
   carries loratool's configuration commands (`tools/loratool.py`).
3. **RNode**: entered when the program sends RNode's `DETECT` (Reticulum and `rnodeconf`
   always do). From then on every frame carries RNode's 1-byte header, and packets up to
   508 bytes are split over two LoRa frames, like a real RNode. The program sets the radio,
   and `0x06` is RNode's RADIO_STATE, not SetHardware.

Once in RNode mode, frames keep the header until the program sends `LEAVE`, the port is
closed or USB unplugged (Faketec), or the board reboots. A session that only used SetHardware
also ends after 3 minutes without frames, since the Heltec can't tell when a program is gone. The console then goes back to logs, and the next
program starts again in KISS mode.

## "TNC mode"

For loratool, RNode's "TNC mode" (`rnodeconf -T`) is just:

1. `DETECT`
2. set frequency, bandwidth, TX power, SF, CR
3. `CONF_SAVE`

Nothing else. It saves the radio settings; it is not a separate mode and doesn't change
the framing. That session stays in RNode mode (header on) until it ends as above. A KISS
program that connects later gets the saved settings and raw frames.

## Compatibility

- **KISS program ↔ another KISS LoRa modem**: works (raw frames on both sides).
- **RNode program (Reticulum) ↔ loratool or real RNode**: works (header on both sides).
- **KISS program ↔ real RNode in TNC mode**: doesn't work. A real RNode always adds the
  header, also in TNC mode. Not needed so far. If a program ever does: a setting (e.g.
  `rnodeheader on|off`, default off) that makes `raw()` in `rnode.rs` return false for plain
  KISS too; the header, splitting and joining are already there. It fits in the top bit of
  byte 19 of the saved settings: bytes 18..20 hold the old `rxpre` (at most 1000), which is
  still written but not read.

## SetHardware commands

Host → board `0x06 <op> [data]`, board → host `0x06 <op> <status> [data]`; status 0 = ok,
1 = error with a UTF-8 reason. Only before DETECT.

| op | command | data |
|---|---|---|
| `0x01` | INFO | → status record (61 bytes, layout in `status.rs`) + radio state (u8: 0 on, 1 off, 2 low battery, 3 failed, 4 on with `rxsleep`) + radio errors (u32 LE) + airtime used in the last hour, ms (u32 LE) + version (ASCII) |
| `0x02` | GET | → settings (32 bytes, the flash layout of `settings.rs`) |
| `0x03` | SET | ← settings (32 bytes): validated and applied, not saved |
| `0x04` | SAVE | save the current settings (incomplete ones erase them) |
| `0x05` | SEND | ← UTF-8 text: transmit a text message |
| `0x06` | REBOOT | |
| `0x07` | BOOTLOADER | |
