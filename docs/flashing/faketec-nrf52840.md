# Flashing the Faketec (nRF52840)

Needs the Adafruit nRF52 UF2 bootloader with SoftDevice S140 6.1.1 (check
`SoftDevice:` in `INFO_UF2.TXT` on the bootloader drive). Any other version means
a different app start address and this image won't boot.

1. Download the `.uf2` for your radio module from the latest
   [Build firmware](https://github.com/deade1e/loratool/actions/workflows/build.yml) run:
   - `loratool-faketec-ht-ra62` (HT-RA62, the default)
   - `loratool-faketec-ra01sh` (Ai-Thinker RA-01SH)
2. Enter the bootloader: `tools/loratool.py PORT dfu`, or double-tap RST to GND.
   A `NICENANO` drive appears.
3. Copy the `.uf2` to the drive. The board reboots into the new firmware.

Only the application is written; bootloader, SoftDevice and saved settings are kept.
The watchdog may still run in the bootloader, so copy the file within 5 minutes.
