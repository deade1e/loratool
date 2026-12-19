# KISS mode, RNode mode and "TNC mode"

The USB console has three states:

1. **Shell**: text console (logs and commands).
2. **KISS**: entered on the first KISS frame (`0xC0`). Frames go on air exactly as the
   program sends them, no extra bytes (up to 255), and received frames reach it unchanged,
   like any KISS modem. The radio uses the saved settings.
3. **RNode**: entered when the program sends RNode's `DETECT` (Reticulum and `rnodeconf`
   always do). From then on every frame carries RNode's 1-byte header, and packets up to
   508 bytes are split over two LoRa frames, like a real RNode. The program sets the radio.

Once in RNode mode, frames keep the header until the program sends `LEAVE`, the port is
closed (Faketec) or the board reboots. The next program then starts again in KISS mode.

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
  header, also in TNC mode.
